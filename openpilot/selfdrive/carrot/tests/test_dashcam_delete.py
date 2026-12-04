import asyncio
import os
import sys
import time
import types
import warnings
from pathlib import Path
from types import SimpleNamespace
from aiohttp import web
from aiohttp.test_utils import TestClient, TestServer


def _load_dashcam_modules():
  features_pkg = "openpilot.selfdrive.carrot.server.features"
  if features_pkg not in sys.modules:
    pkg = types.ModuleType(features_pkg)
    pkg.__path__ = [str(Path(__file__).resolve().parents[1] / "server" / "features")]
    sys.modules[features_pkg] = pkg
  from openpilot.selfdrive.carrot.server.features.dashcam import catalog, paths, routes
  return catalog, paths, routes


catalog, paths, routes = _load_dashcam_modules()


def _make_segment(root, name, rlog_bytes=b"rlog-data", video_bytes=b"video-data"):
  seg_dir = root / name
  seg_dir.mkdir(parents=True, exist_ok=True)
  if rlog_bytes is not None:
    (seg_dir / "rlog.zst").write_bytes(rlog_bytes)
  if video_bytes is not None:
    (seg_dir / "qcamera.ts").write_bytes(video_bytes)
  return seg_dir


def _set_old_mtime(path: Path, age_secs: float):
  old = time.time() - age_secs
  if path.is_dir():
    for child in path.rglob("*"):
      os.utime(child, (old, old))
  os.utime(path, (old, old))


def _write_param_file(params_dir: Path, key: str, value: bytes | None):
  path = params_dir / key
  if value is None:
    if path.is_dir():
      path.rmdir()
    elif path.exists():
      path.unlink()
    return
  tmp = params_dir / f".tmp_{key}"
  tmp.write_bytes(value)
  os.replace(tmp, path)


def _run(coro):
  return asyncio.run(coro)


def _setup_app(
  tmp_path,
  monkeypatch,
  *,
  is_onroad_bytes: bytes | None = b"0",
  current_route_bytes: bytes | None = None,
  realtime_snapshot=None,
):
  root = tmp_path / "realdata"
  root.mkdir(parents=True, exist_ok=True)
  params_root = tmp_path / "params"
  params_dir = params_root / "d"
  params_dir.mkdir(parents=True, exist_ok=True)
  if is_onroad_bytes is not None:
    _write_param_file(params_dir, "IsOnroad", is_onroad_bytes)
  if current_route_bytes is not None:
    _write_param_file(params_dir, "CurrentRoute", current_route_bytes)

  monkeypatch.setenv("PARAMS_ROOT", str(params_root))
  monkeypatch.delenv("OPENPILOT_PREFIX", raising=False)
  monkeypatch.setattr(catalog, "DASHCAM_ROOT", str(root))
  monkeypatch.setattr(paths, "DASHCAM_ROOT", str(root))
  monkeypatch.setattr(routes, "DASHCAM_ROOT", str(root))
  routes.invalidate_route_cache()
  app = web.Application()
  if realtime_snapshot is not None:
    with warnings.catch_warnings():
      warnings.simplefilter("ignore")
      app["realtime_broker"] = SimpleNamespace(last_snapshot=realtime_snapshot)
  routes.register(app)
  return root, params_dir, app


def test_delete_route_success_and_refresh(tmp_path, monkeypatch):
  root, _, app = _setup_app(tmp_path, monkeypatch)
  route_ok = "0000042a--0123456789"
  route_keep = "0000042b--abcdef1234"
  _make_segment(root, f"{route_ok}--0", b"a" * 1024, b"b" * 2048)
  _make_segment(root, f"{route_ok}--1", b"c" * 512, b"d" * 4096)
  _make_segment(root, f"{route_keep}--0", b"e" * 256, b"f" * 256)

  async def scenario():
    async with TestClient(TestServer(app)) as client:
      resp = await client.get("/api/dashcam/routes")
      assert resp.status == 200
      listing = await resp.json()
      assert listing["isOnroad"] is False
      assert listing["driveStateUnavailable"] is False
      assert listing["currentRoute"] is None
      assert listing["storage"]["totalBytes"] > 0
      by_route = {item["route"]: item for item in listing["routes"]}
      assert by_route[route_ok]["sizeBytes"] == 1024 + 2048 + 512 + 4096
      assert by_route[route_ok]["deletable"] is True

      del_resp = await client.delete(f"/api/dashcam/routes/{route_ok}")
      assert del_resp.status == 200
      deleted = await del_resp.json()
      assert deleted["ok"] is True
      assert deleted["route"] == route_ok
      assert deleted["deletedSegments"] == 2
      assert deleted["freedBytes"] == 1024 + 2048 + 512 + 4096
      assert deleted["storage"]["totalBytes"] > 0

      assert not (root / f"{route_ok}--0").exists()
      assert not (root / f"{route_ok}--1").exists()
      assert (root / f"{route_keep}--0").exists()

      after_resp = await client.get("/api/dashcam/routes")
      after = await after_resp.json()
      assert after["total"] == 1
      assert after["routes"][0]["route"] == route_keep

  _run(scenario())


def test_direct_uncached_params_and_live_broker_fail_closed(tmp_path, monkeypatch):
  route = "0000042a--0123456789"
  # 1) Live broker reports selfdriveState.enabled = True even while IsOnroad file == b"0"
  root, _, app = _setup_app(
    tmp_path / "live",
    monkeypatch,
    is_onroad_bytes=b"0",
    realtime_snapshot={"services": {"selfdriveState": {"enabled": True}}},
  )
  _make_segment(root, f"{route}--0", b"log", b"vid")

  async def scenario_live():
    async with TestClient(TestServer(app)) as client:
      listing = await (await client.get("/api/dashcam/routes")).json()
      assert listing["isOnroad"] is True
      assert listing["routes"][0]["deletable"] is False
      assert listing["routes"][0]["deleteBlockReason"] == "onroad"

      resp = await client.delete(f"/api/dashcam/routes/{route}")
      assert resp.status == 409
      body = await resp.json()
      assert body["error_code"] == "ONROAD_BLOCKED"
      assert (root / f"{route}--0").exists()

  _run(scenario_live())

  # 2) Direct file edge cases: missing IsOnroad, empty/corrupt IsOnroad, CurrentRoute EISDIR -> 503
  root2, params_dir, app2 = _setup_app(
    tmp_path / "fc",
    monkeypatch,
    is_onroad_bytes=None,
  )
  _make_segment(root2, f"{route}--0", b"log", b"vid")

  async def scenario_fail_closed():
    async with TestClient(TestServer(app2)) as client:
      # Missing IsOnroad file -> 503 DRIVE_STATE_UNAVAILABLE
      listing = await (await client.get("/api/dashcam/routes")).json()
      assert listing["driveStateUnavailable"] is True
      assert listing["routes"][0]["deletable"] is False
      assert listing["routes"][0]["deleteBlockReason"] == "state_unavailable"
      resp = await client.delete(f"/api/dashcam/routes/{route}")
      assert resp.status == 503
      assert (await resp.json())["error_code"] == "DRIVE_STATE_UNAVAILABLE"

      # Empty / unexpected IsOnroad bytes -> 503
      for bad in (b"", b"false", b"0\n", b"2"):
        _write_param_file(params_dir, "IsOnroad", bad)
        resp = await client.delete(f"/api/dashcam/routes/{route}")
        assert resp.status == 503, bad
        assert (await resp.json())["error_code"] == "DRIVE_STATE_UNAVAILABLE"

      # IsOnroad == b"1" -> 409 ONROAD_BLOCKED
      _write_param_file(params_dir, "IsOnroad", b"1")
      resp = await client.delete(f"/api/dashcam/routes/{route}")
      assert resp.status == 409
      assert (await resp.json())["error_code"] == "ONROAD_BLOCKED"

      # IsOnroad == b"0", CurrentRoute is a directory (EISDIR) -> 503
      _write_param_file(params_dir, "IsOnroad", b"0")
      (params_dir / "CurrentRoute").mkdir()
      resp = await client.delete(f"/api/dashcam/routes/{route}")
      assert resp.status == 503
      assert (await resp.json())["error_code"] == "DRIVE_STATE_UNAVAILABLE"
      (params_dir / "CurrentRoute").rmdir()
      assert (root2 / f"{route}--0").exists()

  _run(scenario_fail_closed())


def test_offroad_lock_age_controls_listing_and_deletion(tmp_path, monkeypatch):
  root, params_dir, app = _setup_app(tmp_path, monkeypatch)
  route = "0000042a--0123456789"
  segment = _make_segment(root, f"{route}--0")
  rlog_lock = segment / "rlog.lock"
  camera_lock = segment / "fcamera.hevc.lock"
  rlog_lock.touch()
  camera_lock.touch()
  _set_old_mtime(segment, 3 * 60 * 60)
  sibling = root / f"{route}--1"

  async def scenario():
    async with TestClient(TestServer(app)) as client:
      uri = f"/api/dashcam/routes/{route}"
      for lock_age, add_recent_sibling in ((10, False), (-600, False), (3 * 60 * 60, True)):
        _set_old_mtime(rlog_lock, lock_age)
        if add_recent_sibling:
          _make_segment(root, sibling.name)

        resp = await client.get("/api/dashcam/routes")
        assert resp.status == 200
        entry = (await resp.json())["routes"][0]
        assert entry["isActive"] is True
        assert entry["deletable"] is False
        assert entry["deleteBlockReason"] == "active_route"
        resp = await client.delete(uri)
        assert resp.status == 409
        assert (await resp.json())["error_code"] == "ACTIVE_ROUTE_BLOCKED"
        assert rlog_lock.exists() and camera_lock.exists()

      for path in sibling.iterdir():
        path.unlink()
      sibling.rmdir()
      entry = (await (await client.get("/api/dashcam/routes")).json())["routes"][0]
      assert entry["isActive"] is False
      assert entry["deletable"] is True

      _write_param_file(params_dir, "IsOnroad", b"1")
      resp = await client.delete(uri)
      assert resp.status == 409
      assert (await resp.json())["error_code"] == "ONROAD_BLOCKED"
      assert rlog_lock.exists() and camera_lock.exists()

      _write_param_file(params_dir, "IsOnroad", b"0")
      resp = await client.delete(uri)
      assert resp.status == 200
      assert (await resp.json())["deletedSegments"] == 1
      assert not segment.exists()

  _run(scenario())


def test_offroad_current_route_and_empty_or_nested_lock_and_multi_rlog(tmp_path, monkeypatch):
  route = "0000042a--0123456789"
  root, _, app = _setup_app(
    tmp_path,
    monkeypatch,
    is_onroad_bytes=b"0",
    current_route_bytes=route.encode("utf-8"),
  )
  seg0 = _make_segment(root, f"{route}--0", b"valid-rlog", b"vid")
  # Empty fallback rlog alongside valid rlog.zst must not mask completeness
  (seg0 / "rlog").write_bytes(b"")
  assert catalog.segment_is_complete(f"{route}--0") is True

  async def scenario():
    async with TestClient(TestServer(app)) as client:
      # Recent offroad CurrentRoute -> blocked (409)
      resp = await client.delete(f"/api/dashcam/routes/{route}")
      assert resp.status == 409
      assert (await resp.json())["error_code"] == "ACTIVE_ROUTE_BLOCKED"

      # Nested .lock inside completed segment -> BOTH GET and DELETE agree on active/blocked
      nested = seg0 / "sub"
      nested.mkdir()
      lock_file = nested / "writer.lock"
      lock_file.write_bytes(b"")
      _set_old_mtime(seg0, 300)
      _set_old_mtime(lock_file, 10)
      listing = await (await client.get("/api/dashcam/routes")).json()
      assert listing["routes"][0]["isActive"] is True
      assert listing["routes"][0]["deletable"] is False
      resp = await client.delete(f"/api/dashcam/routes/{route}")
      assert resp.status == 409

      # Remove nested lock; add freshly created empty segment dir -> protected (409)
      lock_file.unlink()
      nested.rmdir()
      empty_seg = root / f"{route}--1"
      empty_seg.mkdir()
      routes.invalidate_route_cache()
      listing = await (await client.get("/api/dashcam/routes")).json()
      assert listing["routes"][0]["isActive"] is True
      assert listing["routes"][0]["deletable"] is False
      resp = await client.delete(f"/api/dashcam/routes/{route}")
      assert resp.status == 409

      # Remove empty dir and ensure seg0 is settled -> settled offroad CurrentRoute IS deletable
      empty_seg.rmdir()
      _set_old_mtime(seg0, 300)
      routes.invalidate_route_cache()
      listing = await (await client.get("/api/dashcam/routes")).json()
      assert listing["routes"][0]["isActive"] is False
      assert listing["routes"][0]["deletable"] is True
      resp = await client.delete(f"/api/dashcam/routes/{route}")
      assert resp.status == 200
      assert (await resp.json())["deletedSegments"] == 1

  _run(scenario())


def test_delete_route_rejects_traversal_symlinks_mixed_unicode_and_get_parity(tmp_path, monkeypatch):
  root, _, app = _setup_app(tmp_path, monkeypatch)
  outside = tmp_path / "outside"
  outside.mkdir()
  (outside / "keep.txt").write_text("safe")

  sym_route = "0000042c--1122334455"
  os.symlink(str(outside), str(root / f"{sym_route}--0"))

  nested_route = "0000042d--6677889900"
  seg = _make_segment(root, f"{nested_route}--0", b"log", b"vid")
  os.symlink(str(outside), str(seg / "escape"))

  mixed_route = "0000042e--7788990011"
  mixed_ok = _make_segment(root, f"{mixed_route}--0", b"log", b"vid")
  mixed_non_ascii = _make_segment(root, f"{mixed_route}--١", b"log", b"vid")

  top_sym_route = "00000430--2233445566"
  _make_segment(root, f"{top_sym_route}--0", b"log", b"vid")
  os.symlink(str(outside), str(root / f"{top_sym_route}--1"))

  non_digit_route = "00000431--3344556677"
  _make_segment(root, f"{non_digit_route}--0", b"log", b"vid")
  (root / f"{non_digit_route}--tmp").mkdir()

  async def scenario():
    async with TestClient(TestServer(app)) as client:
      # GET parity: nested symlink, top-level symlink sibling, non-digit sibling, and mixed non-ASCII
      # MUST all report deletable: False matching DELETE 400 rejection.
      listing = await (await client.get("/api/dashcam/routes")).json()
      by_route = {item["route"]: item for item in listing["routes"]}
      assert by_route[nested_route]["deletable"] is False
      assert by_route[nested_route]["deleteBlockReason"] == "symlink_rejected"
      assert by_route[top_sym_route]["deletable"] is False
      assert by_route[top_sym_route]["deleteBlockReason"] == "symlink_rejected"
      assert by_route[mixed_route]["deletable"] is False
      assert by_route[mixed_route]["deleteBlockReason"] == "invalid_route"
      assert by_route[non_digit_route]["deletable"] is False
      assert by_route[non_digit_route]["deleteBlockReason"] == "invalid_route"

      resp = await client.delete(f"/api/dashcam/routes/{top_sym_route}")
      assert resp.status == 400
      assert (await resp.json())["error_code"] == "SYMLINK_REJECTED"

      resp = await client.delete(f"/api/dashcam/routes/{non_digit_route}")
      assert resp.status == 400
      assert (await resp.json())["error_code"] == "INVALID_ROUTE"

      for bad in ("..%2Fetc", "boot", "0000042a--0123456789--0", "foo/bar", "٢٠٢٦-١٢-٠٤--١٠-٢٠-٣٠"):
        resp = await client.delete(f"/api/dashcam/routes/{bad}")
        assert resp.status == 400, bad
        assert (await resp.json())["error_code"] == "INVALID_ROUTE"

      # Mixed ASCII + non-ASCII suffix -> reject entire route with 400, zero partial deletion
      resp = await client.delete(f"/api/dashcam/routes/{mixed_route}")
      assert resp.status == 400
      assert (await resp.json())["error_code"] == "INVALID_ROUTE"
      assert mixed_ok.exists()
      assert mixed_non_ascii.exists()

      resp = await client.delete(f"/api/dashcam/routes/{sym_route}")
      assert resp.status == 400
      assert (await resp.json())["error_code"] == "SYMLINK_REJECTED"
      assert (outside / "keep.txt").exists()

      resp = await client.delete(f"/api/dashcam/routes/{nested_route}")
      assert resp.status == 400
      assert (await resp.json())["error_code"] == "SYMLINK_REJECTED"
      assert (outside / "keep.txt").exists()

      resp = await client.delete("/api/dashcam/routes/00000999--0123456789")
      assert resp.status == 404
      assert (await resp.json())["error_code"] == "ROUTE_NOT_FOUND"

  _run(scenario())


def test_200_segment_large_route_fd_bound_cache_bound_and_mid_delete_invalidation(tmp_path, monkeypatch):
  root, _, _ = _setup_app(tmp_path, monkeypatch)
  # 1) 200-segment large route deletion must keep open FDs O(depth) with zero leaks
  big_route = "0000042a--0123456789"
  for i in range(200):
    seg = _make_segment(root, f"{big_route}--{i}", b"log", b"vid")
    sub = seg / "meta"
    sub.mkdir()
    (sub / "info.txt").write_bytes(b"ok")

  baseline_fds = len(os.listdir("/proc/self/fd"))
  peak_fds = baseline_fds

  def tracking_state():
    nonlocal peak_fds
    cur = len(os.listdir("/proc/self/fd"))
    if cur > peak_fds:
      peak_fds = cur
    return routes.DriveRuntimeState(is_onroad=False, current_route=None, state_unavailable=False)

  res = routes.delete_dashcam_route(big_route, state_reader=tracking_state)
  assert res["deletedSegments"] == 200
  after_fds = len(os.listdir("/proc/self/fd"))
  assert (peak_fds - baseline_fds) < 32, f"FD spike too large: {peak_fds - baseline_fds}"
  assert after_fds == baseline_fds

  # 2) Mid-delete onroad transition must invalidate cache
  route = "0000042b--abcdef1234"
  _make_segment(root, f"{route}--0", b"log0", b"vid0")
  _make_segment(root, f"{route}--1", b"log1", b"vid1")
  assert len(routes.cached_dashcam_routes()) == 1

  def flaky_state():
    return routes.DriveRuntimeState(is_onroad=(not (root / f"{route}--0").exists()))

  try:
    routes.delete_dashcam_route(route, state_reader=flaky_state)
    raise AssertionError("expected 409 mid-delete")
  except routes.DashcamDeleteError as exc:
    assert exc.status == 409
    assert exc.error_code == "ONROAD_BLOCKED"

  assert not (root / f"{route}--0").exists()
  assert (root / f"{route}--1").exists()
  refreshed = routes.cached_dashcam_routes()
  assert len(refreshed) == 1
  assert refreshed[0]["segmentCount"] == 1

  # 3) Cache bound check
  monkeypatch.setattr(catalog, "MAX_CACHED_SEGMENT_SIZES", 4)
  catalog.invalidate_segment_time_cache()
  for idx in range(8):
    seg_name = f"0000042f--1234567890--{idx}"
    _make_segment(root, seg_name, b"x", b"y")
    catalog.segment_size_bytes(seg_name)
  assert len(catalog._segment_size_cache) <= 4


def test_empty_openpilot_prefix_reads_params_root_directly(tmp_path, monkeypatch):
  root = tmp_path / "realdata"
  root.mkdir(parents=True, exist_ok=True)
  params_root = tmp_path / "params"
  # Plant a stale IsOnroad="0" under /d to prove empty OPENPILOT_PREFIX ignores /d!
  stale_d = params_root / "d"
  stale_d.mkdir(parents=True, exist_ok=True)
  _write_param_file(stale_d, "IsOnroad", b"0")

  monkeypatch.setenv("PARAMS_ROOT", str(params_root))
  monkeypatch.setenv("OPENPILOT_PREFIX", "")
  monkeypatch.setattr(catalog, "DASHCAM_ROOT", str(root))
  monkeypatch.setattr(paths, "DASHCAM_ROOT", str(root))
  monkeypatch.setattr(routes, "DASHCAM_ROOT", str(root))
  routes.invalidate_route_cache()

  route = "0000042a--0123456789"
  _make_segment(root, f"{route}--0", b"log", b"vid")
  app = web.Application()
  routes.register(app)

  async def scenario():
    async with TestClient(TestServer(app)) as client:
      # 1) Missing PARAMS_ROOT/IsOnroad -> 503 even though PARAMS_ROOT/d/IsOnroad == "0"
      resp = await client.delete(f"/api/dashcam/routes/{route}")
      assert resp.status == 503
      assert (await resp.json())["error_code"] == "DRIVE_STATE_UNAVAILABLE"

      # 2) PARAMS_ROOT/IsOnroad == "1" -> 409 ONROAD_BLOCKED
      _write_param_file(params_root, "IsOnroad", b"1")
      resp = await client.delete(f"/api/dashcam/routes/{route}")
      assert resp.status == 409
      assert (await resp.json())["error_code"] == "ONROAD_BLOCKED"

      # 3) PARAMS_ROOT/IsOnroad == "0" -> 200 OK
      _write_param_file(params_root, "IsOnroad", b"0")
      resp = await client.delete(f"/api/dashcam/routes/{route}")
      assert resp.status == 200
      assert (await resp.json())["deletedSegments"] == 1
      assert not (root / f"{route}--0").exists()

  _run(scenario())


def test_lock_and_onroad_after_readdir_before_first_unlink_preserve_all_files(tmp_path, monkeypatch):
  for lock_name, stale_at_start in ((".lock", False), ("fcamera.hevc.lock", False), ("rlog.lock", True)):
    root, _, _ = _setup_app(tmp_path / f"case_{lock_name.replace('.', '_')}", monkeypatch)
    route = "0000042a--0123456789"
    seg0 = _make_segment(root, f"{route}--0", b"important-rlog", b"important-vid")
    lock_path = seg0 / lock_name
    if stale_at_start:
      lock_path.touch()
      _set_old_mtime(seg0, 3 * 60 * 60)
    injected = {"done": False}

    def inject_lock():
      if not injected["done"]:
        injected["done"] = True
        lock_path.write_bytes(b"new")

    try:
      routes.delete_dashcam_route(route, before_entry_delete=inject_lock)
      raise AssertionError(f"expected 409 for {lock_name}")
    except routes.DashcamDeleteError as exc:
      assert exc.status == 409
      assert exc.error_code == "ACTIVE_ROUTE_BLOCKED"

    # Zero files deleted! Both log and video preserved intact.
    assert lock_path.read_bytes() == b"new"
    assert (seg0 / "rlog.zst").exists(), lock_name
    assert (seg0 / "qcamera.ts").exists(), lock_name

  # Uncached IsOnroad="1" flip right after os.listdir and before first unlink -> 409, 0 deleted.
  root, params_dir, _ = _setup_app(tmp_path / "case_onroad", monkeypatch)
  route = "0000042a--0123456789"
  seg0 = _make_segment(root, f"{route}--0", b"important-rlog", b"important-vid")

  def flip_onroad():
    _write_param_file(params_dir, "IsOnroad", b"1")

  try:
    routes.delete_dashcam_route(route, before_entry_delete=flip_onroad)
    raise AssertionError("expected 409 on mid-loop onroad flip")
  except routes.DashcamDeleteError as exc:
    assert exc.status == 409
    assert exc.error_code == "ONROAD_BLOCKED"

  assert (seg0 / "rlog.zst").exists()
  assert (seg0 / "qcamera.ts").exists()
