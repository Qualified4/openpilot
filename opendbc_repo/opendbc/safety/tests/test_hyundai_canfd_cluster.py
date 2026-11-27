import ctypes
import os
from pathlib import Path
import shlex
import subprocess
import sys

import pytest



@pytest.fixture(scope="session")
def native(tmp_path_factory):
  root = next(p for p in Path(__file__).resolve().parents if (p / "panda/board").is_dir())
  output = tmp_path_factory.mktemp("cluster-native") / ("safety.dll" if sys.platform == "win32" else "safety.so")
  compiler = shlex.split(os.environ.get("CC", "cc"))
  subprocess.run([*compiler, "-shared", "-fPIC", "-O2", f"-I{root / 'panda/board'}",
                  f"-I{root / 'opendbc_repo/opendbc/safety'}", f"-I{root / 'panda'}",
                  str(Path(__file__).with_name("hyundai_canfd_cluster.c")), "-o", str(output)], check=True)
  return load_native(output)


def load_native(output):
  lib = ctypes.CDLL(str(output))
  lib.alt2_test_init.argtypes = [ctypes.c_int]
  lib.cluster_test_packet.argtypes = [ctypes.c_int, ctypes.c_int, ctypes.c_int, ctypes.POINTER(ctypes.c_uint8),
                                    ctypes.c_uint32, ctypes.c_bool, ctypes.c_bool, ctypes.c_bool]
  lib.cluster_test_packet.restype = ctypes.c_int
  return lib


class Hooks:
  def __init__(self, lib, param=157):
    self.lib = lib
    lib.alt2_test_init(param)

  def packet(self, address, data, now, tx=False, bus=None, extended=False, relay=False):
    if bus is None:
      bus = 0 if tx else 2
    buf = (ctypes.c_uint8 * len(data)).from_buffer_copy(data)
    result = self.lib.cluster_test_packet(address, bus, len(data), buf, now, tx, extended, relay)
    return result, bytes(buf)

  def tx(self, address, data, now=1000, **kwargs):
    return self.packet(address, data, now, tx=True, **kwargs)[0]

  def rx(self, address, data, now=2000, **kwargs):
    return self.packet(address, data, now, **kwargs)
