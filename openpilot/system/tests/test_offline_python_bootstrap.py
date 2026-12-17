import ast
import hashlib
import tomllib
import zipfile
from pathlib import Path

from openpilot.common.basedir import BASEDIR


def _wheel_metadata(wheel: Path) -> str:
  with zipfile.ZipFile(wheel) as archive:
    metadata = next(name for name in archive.namelist() if name.endswith(".dist-info/METADATA"))
    return archive.read(metadata).decode("utf-8")


def _wheel_contains(wheel: Path, suffix: str) -> bool:
  with zipfile.ZipFile(wheel) as archive:
    return any(name.endswith(suffix) for name in archive.namelist())


def _locked_wheel_hashes() -> dict[str, str]:
  lock = tomllib.loads((Path(BASEDIR) / "uv.lock").read_text(encoding="utf-8"))
  return {
    wheel["url"].rsplit("/", 1)[-1]: wheel["hash"]
    for package in lock["package"]
    for wheel in package.get("wheels", [])
  }


def _assert_locked_wheels(expected: dict[str, str]) -> None:
  wheel_dir = Path(BASEDIR) / "third_party/wheels"
  locked_wheels = _locked_wheel_hashes()
  for package, version in expected.items():
    wheels = list(wheel_dir.glob(f"{package}-{version}-*.whl"))
    assert len(wheels) == 1
    wheel = wheels[0]
    assert locked_wheels[wheel.name] == f"sha256:{hashlib.sha256(wheel.read_bytes()).hexdigest()}"


def test_required_agnos_19_python_dependency_is_available_offline() -> None:
  wheel_dir = Path(BASEDIR) / "third_party/wheels"
  pyserial = wheel_dir / "pyserial-3.5-py2.py3-none-any.whl"

  assert pyserial.is_file()
  assert "Name: pyserial" in _wheel_metadata(pyserial)


def test_optional_shapely_dependency_is_available_for_agnos_19() -> None:
  wheel_dir = Path(BASEDIR) / "third_party/wheels"
  wheels = list(wheel_dir.glob("shapely-*-cp312-*aarch64.whl"))

  assert len(wheels) == 1
  assert "Name: shapely" in _wheel_metadata(wheels[0])


def test_xiaoge_opencv_dependency_is_available_offline() -> None:
  _assert_locked_wheels({"opencv_python_headless": "4.13.0.92"})
  wheel_dir = Path(BASEDIR) / "third_party/wheels"
  wheel = next(wheel_dir.glob("opencv_python_headless-4.13.0.92-cp37-abi3-*aarch64.whl"))
  assert "Name: opencv-python-headless" in _wheel_metadata(wheel)
  assert _wheel_contains(wheel, "cv2/cv2.abi3.so")


def test_legacy_native_build_dependencies_are_available_for_agnos_19() -> None:
  wheel_dir = Path(BASEDIR) / "third_party/wheels"
  expected = {
    "eigen-3.4.0-py3-none-linux_aarch64.whl": "Name: eigen",
    "libjpeg-3.1.0-py3-none-linux_aarch64.whl": "Name: libjpeg",
  }

  for filename, package_name in expected.items():
    wheel = wheel_dir / filename
    assert wheel.is_file()
    assert package_name in _wheel_metadata(wheel)

  assert _wheel_contains(wheel_dir / "eigen-3.4.0-py3-none-linux_aarch64.whl", "eigen/install/eigen3/Eigen/Dense")
  assert _wheel_contains(wheel_dir / "libjpeg-3.1.0-py3-none-linux_aarch64.whl", "libjpeg/install/include/jpeglib.h")
  assert _wheel_contains(wheel_dir / "libjpeg-3.1.0-py3-none-linux_aarch64.whl", "libjpeg/install/lib/libjpeg.a")


def test_packaged_acados_is_available_offline_with_matching_casadi() -> None:
  _assert_locked_wheels({"comma_deps_acados": "0.2.2.post103"})
  wheel_dir = Path(BASEDIR) / "third_party/wheels"
  wheel = next(wheel_dir.glob("comma_deps_acados-0.2.2.post103-*aarch64.whl"))
  for suffix in (
    "acados/__init__.py",
    "acados/acados_template/acados_ocp_solver_pyx.pyx",
    "acados/acados_template/acados_solver_common.pxd",
    "acados/install/include/acados_c/ocp_nlp_interface.h",
    "acados/install/bin/t_renderer",
    "acados/install/lib/libacados.so",
    "acados/install/lib/libblasfeo.so",
    "acados/install/lib/libhpipm.so",
    "acados/install/lib/libqpOASES_e.so.3.1",
    "casadi/__init__.py",
  ):
    assert _wheel_contains(wheel, suffix), suffix
  project = tomllib.loads((Path(BASEDIR) / "pyproject.toml").read_text(encoding="utf-8"))
  assert not any(dep.startswith("casadi") for dep in project["project"]["dependencies"])


def test_packaged_json11_and_catch2_are_available_offline() -> None:
  _assert_locked_wheels({"comma_deps_json11": "20170411.0.post103", "comma_deps_catch2": "2.13.10.post96"})
  wheel_dir = Path(BASEDIR) / "third_party/wheels"
  json11 = next(wheel_dir.glob("comma_deps_json11-20170411.0.post103-*aarch64.whl"))
  catch2 = next(wheel_dir.glob("comma_deps_catch2-2.13.10.post96-*.whl"))
  assert _wheel_contains(json11, "json11/install/include/json11/json11.hpp")
  assert _wheel_contains(json11, "json11/install/lib/libjson11.a")
  assert _wheel_contains(catch2, "catch2/install/include/catch2/catch.hpp")


def test_minimal_build_does_not_import_test_only_catch2() -> None:
  source = (Path(BASEDIR) / "SConstruct").read_text(encoding="utf-8")
  nodes = ast.parse(source).body
  start = next(i for i, node in enumerate(nodes) if isinstance(node, ast.Assign) and
               any(isinstance(target, ast.Name) and target.id == "pkg_names" for target in node.targets))
  end = next(i for i, node in enumerate(nodes) if isinstance(node, ast.Assign) and
             any(isinstance(target, ast.Name) and target.id == "pkgs" for target in node.targets))
  package_selection = compile(ast.Module(body=nodes[start:end], type_ignores=[]), "SConstruct", "exec")
  for arch in ("x86_64", "aarch64", "larch64", "Darwin"):
    for extras in (False, True):
      scope = {"arch": arch, "GetOption": {"extras": extras}.__getitem__}
      exec(package_selection, scope)
      assert "json11" in scope["pkg_names"]
      assert ("catch2" in scope["pkg_names"]) == extras


def test_carrot_aiohttp_runtime_is_available_offline() -> None:
  wheel_dir = Path(BASEDIR) / "third_party/wheels"
  expected = {
    "aiohttp": "3.13.3",
    "aiohappyeyeballs": "2.6.1",
    "aiosignal": "1.4.0",
    "attrs": "26.1.0",
    "frozenlist": "1.8.0",
    "multidict": "6.7.1",
    "propcache": "0.4.1",
    "yarl": "1.23.0",
    "idna": "3.11",
    "typing_extensions": "4.15.0",
  }

  _assert_locked_wheels(expected)

  assert _wheel_contains(next(wheel_dir.glob("aiohttp-3.13.3-*.whl")), "aiohttp/_http_parser.cpython-312-aarch64-linux-gnu.so")


def test_remaining_legacy_runtime_dependencies_are_available_offline() -> None:
  _assert_locked_wheels({
    "brotli": "1.2.0",
    "crcmod_plus": "2.3.1",
    "json_rpc": "1.15.0",
    "psutil": "7.2.2",
    "pyusb": "1.3.1",
    "qrcode": "8.2",
  })


def test_larch64_sconstruct_omits_dependencies_removed_from_agnos_19() -> None:
  sconstruct = (Path(BASEDIR) / "SConstruct").read_text(encoding="utf-8")

  assert 'if arch == "larch64":' in sconstruct
  assert "name not in ('bzip2', 'libyuv')" in sconstruct


def test_sconstruct_preserves_bootstrap_pythonpath_for_generated_code() -> None:
  sconstruct = (Path(BASEDIR) / "SConstruct").read_text(encoding="utf-8")

  assert 'os.environ.get("PYTHONPATH")' in sconstruct
  assert 'external_pythonpath.split(os.pathsep)' in sconstruct
  assert '"PYTHONPATH": os.pathsep.join(scons_python_paths)' in sconstruct


def test_shared_ffmpeg_runtime_path_matches_current_comma() -> None:
  sconstruct = (Path(BASEDIR) / "SConstruct").read_text(encoding="utf-8")

  assert "RPATH=[ffmpeg.LIB_DIR] if ffmpeg_shared else []" in sconstruct


def test_optional_egpu_scons_target_is_not_gated_by_second_usb_scan() -> None:
  source = (Path(BASEDIR) / "openpilot/selfdrive/modeld/SConscript").read_text(encoding="utf-8")

  assert "USBGPU = os.getenv('BUILD_USB_GPU_MODEL') == '1'" in source
  assert "and usbgpu_present()" not in source


def test_model_compiler_uses_isolated_agnos_core() -> None:
  source = (Path(BASEDIR) / "openpilot/selfdrive/modeld/SConscript").read_text(encoding="utf-8")

  assert "taskset = 'taskset -c 7 ' if arch == 'larch64' else ''" in source
  assert "{taskset}python3" in source


def test_tinygrad_waits_for_custom_egpu_pcie_link_training() -> None:
  source = (Path(BASEDIR) / "tinygrad_repo/tinygrad/runtime/support/usb.py").read_text(encoding="utf-8")

  assert "PCIE_LINK_READY = 0x78" in source
  assert "PCIE_LINK_TIMEOUT_S = 2.0" in source
  assert "self.set_pcie_power(False)" not in source
  assert "self.set_pcie_power(True)" in source
  assert "self.reset_usb_bridge()" not in source
  assert "while ltssm != self.PCIE_LINK_READY" in source
  assert "time.sleep(self.PCIE_LINK_POLL_INTERVAL_S)" in source


def test_tinygrad_bounds_usbgpu_copy_staging_transfers() -> None:
  source = (Path(BASEDIR) / "tinygrad_repo/tinygrad/runtime/ops_amd.py").read_text(encoding="utf-8")

  assert "USBGPU_COPY_BUFFER_SIZE = 256 * 1024" in source
  assert "size=USBGPU_COPY_BUFFER_SIZE" in source
