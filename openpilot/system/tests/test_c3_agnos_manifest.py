import json
import os
import re
import subprocess
from pathlib import Path

import pytest

from openpilot.common.basedir import BASEDIR


TICI_DIR = Path(BASEDIR) / "openpilot/system/hardware/tici"


def _load_manifest(name: str) -> list[dict]:
  return json.loads((TICI_DIR / name).read_text(encoding="utf-8"))


def test_c3x_manifest_uses_official_agnos_20_8_images() -> None:
  c3x = {partition["name"]: partition for partition in _load_manifest("agnos.json")}

  assert c3x["boot"]["hash_raw"] == "fcf2f84d9eac25c34262f34abea4415c3d6947f4537b3b7d3f2e2b7e47c785c3"
  assert c3x["system"]["hash_raw"] == "51242fd7fc3802fa56777cc442110a13c671015d6bbd5438bcff7d785c74813f"
  for partition in c3x.values():
    assert partition["url"].startswith("https://commadist.azureedge.net/agnosupdate/")
    assert "carrot" not in partition["url"]


def test_c3_manifest_keeps_carrot_agnos_19_8_bluetooth_images() -> None:
  c3 = {partition["name"]: partition for partition in _load_manifest("agnos-tici.json")}

  assert c3["boot"]["hash_raw"] == "9d1c81ef890edf349e0919260a850ab5d1f95162fbd4b262cfcd52d92c0ac0b8"
  assert c3["system"]["hash_raw"] == "375c5d22335770ac08750660bb5b29a3331c550d6a9875b35f36b88af792ea44"
  assert "agnos-19.8-carrot-bt1" in c3["boot"]["url"]
  assert "agnos-19.8-carrot-bt1" in c3["system"]["url"]
  assert "alt" not in c3["system"]


def test_c3_manifest_preserves_proven_legacy_firmware() -> None:
  c3 = {partition["name"]: partition for partition in _load_manifest("agnos-tici.json")}
  expected_hashes = {
    "xbl": "6710967ca9701f205d7ab19c3a9b0dd2f547e65b3d96048b7c2b03755aafa0f1",
    "xbl_config": "63922cfbfdf4ab87986c4ba8f3a4df5bf28414b3f71a29ec5947336722215535",
    "abl": "32a2174b5f764e95dfc54cf358ba01752943b1b3b90e626149c3da7d5f1830b6",
    "aop": "21370172e590bd4ea907a558bcd6df20dc7a6c7d38b8e62fdde18f4a512ba9e9",
    "devcfg": "d7d7e52963bbedbbf8a7e66847579ca106a0a729ce2cf60f4b8d8ea4b535d620",
  }

  assert {name: c3[name]["hash_raw"] for name in expected_hashes} == expected_hashes


def _agnos_rule(model: bytes | None, tmp_path: Path) -> tuple[str, str]:
  """Run the real launch_env.sh rule the launcher, updated and Rust share."""
  model_file = tmp_path / "model"
  if model is not None:
    model_file.write_bytes(model)
  env = {k: v for k, v in os.environ.items() if not k.startswith("AGNOS_")}
  env["AGNOS_VERSION"] = "inherited"
  env["AGNOS_MODEL_FILE"] = str(model_file)
  out = subprocess.check_output(
    ["bash", "-c", 'source launch_env.sh && printf "%s\\n%s" "$AGNOS_VERSION" "$AGNOS_MANIFEST"'],
    cwd=BASEDIR, env=env, text=True)
  version, _, manifest = out.partition("\n")
  return version, manifest


@pytest.mark.parametrize("model, version, manifest", [
  (b"comma tici\0", "19.8-carrot-bt1", "agnos-tici.json"),
  (b"comma c3\0", "19.8-carrot-bt1", "agnos-tici.json"),
  (b"comma tizi\0", "20.8", "agnos.json"),
  (b"comma mici\0", "20.8", "agnos.json"),
])
def test_each_model_gets_one_version_and_manifest(model, version, manifest, tmp_path) -> None:
  assert _agnos_rule(model, tmp_path) == (version, f"openpilot/system/hardware/tici/{manifest}")
  assert (Path(BASEDIR) / f"openpilot/system/hardware/tici/{manifest}").is_file()


@pytest.mark.parametrize("model", [None, b"", b"\0", b"comma c3x-clone\0"])
def test_unknown_or_unreadable_model_gets_no_agnos_update(model, tmp_path) -> None:
  assert _agnos_rule(model, tmp_path) == ("", "")


def test_every_caller_uses_the_launch_env_rule() -> None:
  launcher = (Path(BASEDIR) / "rust/crates/runtime-core/src/agnos_target.rs").read_text(encoding="utf-8")
  updater = (Path(BASEDIR) / "openpilot/system/updated/updated.py").read_text(encoding="utf-8")
  script = launcher.split("pub const SCRIPT:", 1)[1].split("\n\n", 1)[0]
  assert r'AGNOS_MODEL_FILE=\"$1\"' in script
  assert "unset AGNOS_MODEL_FILE" in updater
  for source in (script, updater):
    assert "AGNOS_MANIFEST" in source
    assert "launch_env.sh" in source
    assert "devicetree/base/model" not in source
    assert "agnos-tici.json" not in source


@pytest.mark.parametrize("name", ["agnos.json", "agnos-tici.json"])
def test_manifest_entries_fit_the_updater(name) -> None:
  for partition in _load_manifest(name):
    for key in ("hash", "hash_raw"):
      assert re.fullmatch(r"[0-9a-f]{64}", partition[key]), (name, partition["name"], key)
    assert isinstance(partition["size"], int) and partition["size"] > 0
    assert partition["url"].endswith(".img.xz")
    assert partition["url"].startswith(("https://commadist.azureedge.net/agnosupdate/",
                                        "https://github.com/ajouatom/agnos-builder/releases/download/"))
    if partition["name"] in ("boot", "system"):
      assert re.fullmatch(r"[0-9a-f]{64}", partition["compressed_hash"])
      assert isinstance(partition["compressed_size"], int) and partition["compressed_size"] > 0
