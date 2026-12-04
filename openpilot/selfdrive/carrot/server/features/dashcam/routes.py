import asyncio
import dataclasses
import errno
import mimetypes
import os
import stat as stat_mod
import threading
import time
from typing import Callable
from urllib.parse import quote

from aiohttp import web

from openpilot.selfdrive.carrot.web_upload import check_web_upload_health, create_web_upload_session

from ...config import DASHCAM_ROOT
from . import upload, upload_jobs
from .catalog import (
  MAX_TRAVERSAL_DEPTH,
  SymlinkRejectedError,
  build_routes,
  compute_segment_times,
  inspect_segment_path,
  inspect_segment_fd,
  inspection_is_active,
  mtime_is_recent,
  invalidate_segment_time_cache,
  route_has_preserve,
  route_inspection_is_active,
  route_size_bytes,
  route_time_bounds,
  segment_file_summary,
  segment_is_complete,
  locked_segment_is_visible,
  source_qlog,
  source_rlog,
  source_video,
  storage_info,
)
from .ffmpeg import browser_video, ensure_preview, ensure_thumbnail
from .report import build_route_report
from .read_state import read_dashcam_read_state, write_dashcam_recent_segment
from .summary_sources import build_route_summary_source
from .paths import (
  classify_route_entry,
  file_size_label,
  is_matching_segment_name,
  relative_time,
  route_name,
  safe_segment,
  segment_dir,
  segment_index,
  validate_route_name,
)

# Safety net only. The route-name index is normally invalidated precisely by the
# recording directory's mtime (adding/removing a segment folder bumps realdata's
# mtime), so fresh segments show up immediately and an idle logs view never
# rescans. This max age just forces an eventual rebuild on the rare filesystem
# that fails to update a directory mtime.
ROUTE_CACHE_MAX_AGE = 300.0
DASHCAM_ROUTE_LIMIT_DEFAULT = 40
DASHCAM_ROUTE_LIMIT_MAX = 200
DASHCAM_SEGMENT_LIMIT_DEFAULT = 10
DASHCAM_SEGMENT_LIMIT_MAX = 2000
DASHCAM_OFFSET_MAX = 1000000
DASHCAM_RECENT_UPLOAD_LIMITS = frozenset((2, 5, 10))
_route_cache_lock = threading.Lock()
# "sig" starts as a unique sentinel so it never equals a real signature tuple and
# the first call always builds. "routes" stays None until populated so an empty
# index (no footage) is still cached instead of rebuilt every request.
_route_cache: dict = {"time": 0.0, "sig": object(), "routes": None}


def client_replay_source_description(segment: str) -> dict:
  """Describe raw replay inputs without running replay preparation or ffmpeg."""
  segment = safe_segment(segment)
  segment_path = segment_dir(segment)
  rlog_path, rlog_name = source_rlog(segment_path)
  video_path, video_name = source_video(segment_path)
  encoded_segment = quote(segment, safe="")
  return {
    "ok": True,
    "mode": "client",
    "segment": segment,
    "segmentIndex": segment_index(segment),
    "rlog": {
      "name": rlog_name,
      "size": os.path.getsize(rlog_path),
      "compression": "zstd" if rlog_name.endswith(".zst") else ("bzip2" if rlog_name.endswith(".bz2") else "none"),
      "url": f"/api/dashcam/replay-source/{encoded_segment}/rlog",
    },
    "video": {
      "name": video_name,
      "size": os.path.getsize(video_path),
      "container": "mp4" if video_name.endswith(".mp4") else "mpegts",
      "url": f"/api/dashcam/replay-source/{encoded_segment}/video",
    },
  }


async def request_upload_segments(request: web.Request) -> tuple[list[str], bool]:
  try:
    body = await request.json()
  except Exception:
    body = {}
  if not isinstance(body, dict):
    raise web.HTTPBadRequest(text="invalid upload request")
  include_all_files = body.get("includeAllFiles", False)
  if not isinstance(include_all_files, bool):
    raise web.HTTPBadRequest(text="includeAllFiles must be a boolean")
  segments = body.get("segments")
  if not isinstance(segments, list):
    one = body.get("segment")
    segments = [one] if one else []
  segments = [safe_segment(str(seg)) for seg in segments if seg]
  if not segments:
    raise web.HTTPBadRequest(text="missing segments")
  incomplete = await asyncio.to_thread(
    lambda: [segment for segment in segments if not segment_is_complete(segment)]
  )
  if incomplete:
    raise web.HTTPConflict(text=f"segment is still recording or incomplete: {incomplete[0]}")
  return segments, include_all_files


def _realdata_signature() -> tuple | None:
  """Cheap change token for the recording directory (one stat). It changes
  whenever a segment folder is added or removed, because POSIX updates a
  directory's mtime when its entries change. Writes to files *inside* a segment
  do not affect it, which is exactly right: the index only holds folder names,
  and per-segment times are hydrated live on every request."""
  try:
    st = os.stat(DASHCAM_ROOT)
  except OSError:
    return None
  return (st.st_mtime_ns, st.st_size)


def cached_dashcam_routes() -> list[dict]:
  sig = _realdata_signature()
  now = time.monotonic()
  with _route_cache_lock:
    cached = _route_cache.get("routes")
    fresh = (now - float(_route_cache.get("time") or 0.0)) < ROUTE_CACHE_MAX_AGE
    if cached is not None and fresh and sig == _route_cache.get("sig"):
      return list(cached)

  # The segment set changed (or first build), so any memoized end epochs for the
  # previous state — including the segment that was still recording last time —
  # must be dropped before the fresh page hydration re-stats what it needs.
  invalidate_segment_time_cache()
  routes = build_routes()
  with _route_cache_lock:
    _route_cache["time"] = time.monotonic()
    _route_cache["sig"] = sig
    _route_cache["routes"] = routes
  return list(routes)


def _newest_first_segments(routes: list[dict]):
  for entry in routes:
    yield from reversed(entry.get("segmentFolders") or [])


def visible_dashcam_routes(*, offroad: bool = False) -> list[dict]:
  """Return the cached catalog and expose offroad locks for the delete controls.

  Completeness is deliberately evaluated outside the five-minute name cache:
  removing rlog.lock changes the segment directory, not the realdata root, so a
  completed segment must become visible on the next frontend refresh.
  """
  routes = cached_dashcam_routes()
  hidden: set[str] = set()
  for segment in _newest_first_segments(routes):
    if segment_is_complete(segment):
      break
    if not locked_segment_is_visible(segment, offroad):
      hidden.add(segment)

  if not hidden:
    return routes

  visible: list[dict] = []
  for entry in routes:
    segments = [segment for segment in entry.get("segmentFolders") or [] if segment not in hidden]
    if not segments:
      continue
    item = dict(entry)
    item["segmentFolders"] = segments
    item["segmentCount"] = len(segments)
    visible.append(item)
  return visible


def recent_completed_dashcam_segments(limit: int) -> list[str]:
  """Newest completed segments across route groups, independent of UI sort."""
  count = int(limit)
  if count not in DASHCAM_RECENT_UPLOAD_LIMITS:
    raise ValueError("unsupported recent log limit")

  completed: list[str] = []
  for segment in _newest_first_segments(cached_dashcam_routes()):
    if not segment_is_complete(segment):
      continue
    completed.append(segment)
    if len(completed) >= count:
      break
  return completed


def bounded_query_int(request: web.Request, name: str, default: int, maximum: int) -> int:
  try:
    value = int(request.query.get(name, str(default)) or default)
  except (TypeError, ValueError):
    value = default
  return max(0 if name == "offset" else 1, min(maximum, value))


def normalized_sort(request: web.Request) -> str:
  value = (request.query.get("sort") or "asc").strip().lower()
  return "desc" if value == "desc" else "asc"


_delete_lock = threading.Lock()


def invalidate_route_cache() -> None:
  with _route_cache_lock:
    _route_cache["time"] = 0.0
    _route_cache["sig"] = object()
    _route_cache["routes"] = None
  invalidate_segment_time_cache()


@dataclasses.dataclass(frozen=True)
class DriveRuntimeState:
  is_onroad: bool = False
  current_route: str | None = None
  state_unavailable: bool = False


def _read_live_engaged(request: web.Request | None) -> bool:
  if request is None:
    return False
  try:
    from ..system import is_drive_engaged
    return bool(is_drive_engaged(request))
  except Exception:
    broker = request.app.get("realtime_broker")
    snapshot = broker.last_snapshot if broker is not None and isinstance(getattr(broker, "last_snapshot", None), dict) else {}
    services = snapshot.get("services") if isinstance(snapshot, dict) else {}
    if not isinstance(services, dict):
      return False
    for name in ("selfdriveState", "controlsState"):
      svc = services.get(name)
      if isinstance(svc, dict) and bool(svc.get("enabled")):
        return True
    return False


def _resolve_params_dir() -> str:
  params_root = os.environ.get("PARAMS_ROOT")
  raw_prefix = os.environ.get("OPENPILOT_PREFIX")
  prefix = "d" if raw_prefix is None else raw_prefix
  if params_root:
    return os.path.join(params_root, prefix) if prefix else params_root
  try:
    from openpilot.common.params import Params
    return Params().get_param_path()
  except ImportError:
    from openpilot.system.hardware import PC
    from openpilot.system.hardware.hw import Paths
    base = os.path.join(Paths.comma_home(), "params") if PC else "/data/params"
    return os.path.join(base, prefix) if prefix else base


def _read_param_file_uncached(params_dir: str, key: str) -> bytes | None:
  dir_flags = os.O_RDONLY | getattr(os, "O_DIRECTORY", 0)
  dir_fd = os.open(params_dir, dir_flags)
  try:
    file_flags = os.O_RDONLY | getattr(os, "O_NOFOLLOW", 0)
    try:
      fd = os.open(key, file_flags, dir_fd=dir_fd)
    except FileNotFoundError:
      return None
    try:
      chunks: list[bytes] = []
      while True:
        chunk = os.read(fd, 4096)
        if not chunk:
          break
        chunks.append(chunk)
      return b"".join(chunks)
    finally:
      os.close(fd)
  finally:
    os.close(dir_fd)


def runtime_drive_state(request: web.Request | None = None) -> DriveRuntimeState:
  engaged = False
  try:
    engaged = _read_live_engaged(request)
  except Exception:
    return DriveRuntimeState(is_onroad=False, current_route=None, state_unavailable=True)
  try:
    params_dir = _resolve_params_dir()
    raw_onroad = _read_param_file_uncached(params_dir, "IsOnroad")
  except Exception:
    return DriveRuntimeState(is_onroad=bool(engaged), current_route=None, state_unavailable=True)

  if raw_onroad == b"0":
    onroad = False
  elif raw_onroad == b"1":
    onroad = True
  else:
    # Missing, empty, or unexpected bytes -> strict Fail-Closed (503).
    return DriveRuntimeState(is_onroad=bool(engaged), current_route=None, state_unavailable=True)

  try:
    raw_route = _read_param_file_uncached(params_dir, "CurrentRoute")
    if raw_route is None:
      route_text = None
    else:
      route_text = raw_route.decode("utf-8").strip() or None
  except Exception:
    return DriveRuntimeState(
      is_onroad=bool(onroad or engaged),
      current_route=None,
      state_unavailable=True,
    )

  return DriveRuntimeState(
    is_onroad=bool(onroad or engaged),
    current_route=route_text,
    state_unavailable=False,
  )


def _read_realdata_top_level_entries() -> list[str] | None:
  try:
    return os.listdir(DASHCAM_ROOT)
  except OSError:
    return None


def _route_delete_status(
  route_id: str,
  segments: list[str],
  *,
  top_level_entries: list[str] | None = None,
  is_current_route: bool = False,
) -> tuple[bool, bool, str | None]:
  """Evaluate a route's full top-level `<route>--*` candidates under `DASHCAM_ROOT`
  matching `delete_dashcam_route` 100% (including top-level symlinks and non-digit suffixes).
  Returns `(has_invalid_top_level, is_active, unsafe_reason)`.
  """
  entries = top_level_entries if top_level_entries is not None else _read_realdata_top_level_entries()
  if entries is None:
    return False, False, "uninspectable"

  has_invalid_top_level = False
  inspections = []
  unsafe_reason: str | None = None
  checked: set[str] = set()

  def inspect(full_path: str) -> None:
    nonlocal unsafe_reason
    try:
      inspections.append(inspect_segment_path(full_path))
    except SymlinkRejectedError:
      unsafe_reason = "symlink_rejected"
    except OSError:
      if unsafe_reason is None:
        unsafe_reason = "uninspectable"

  for entry_name in entries:
    kind = classify_route_entry(entry_name, route_id)
    if kind == "invalid":
      has_invalid_top_level = True
      continue
    if kind != "valid":
      continue
    checked.add(entry_name)
    full_path = os.path.join(DASHCAM_ROOT, entry_name)
    try:
      st = os.lstat(full_path)
    except FileNotFoundError:
      continue
    except OSError:
      if unsafe_reason is None:
        unsafe_reason = "uninspectable"
      continue
    if stat_mod.S_ISLNK(st.st_mode):
      unsafe_reason = "symlink_rejected"
      continue
    if not stat_mod.S_ISDIR(st.st_mode):
      # Matches `_open_pinned_segment`: non-directory regular files are skipped.
      continue
    inspect(full_path)

  for segment in reversed(segments):
    if segment not in checked:
      inspect(os.path.join(DASHCAM_ROOT, segment))

  is_active = route_inspection_is_active(inspections, is_current_route=is_current_route, now_ns=time.time_ns())
  return has_invalid_top_level, is_active, unsafe_reason


class DashcamDeleteError(Exception):
  def __init__(self, status: int, error_code: str, message: str):
    super().__init__(message)
    self.status = status
    self.error_code = error_code
    self.message = message


def _check_delete_guards(state: DriveRuntimeState) -> None:
  if state.is_onroad:
    raise DashcamDeleteError(409, "ONROAD_BLOCKED", "cannot delete drive logs while driving")
  if state.state_unavailable:
    raise DashcamDeleteError(503, "DRIVE_STATE_UNAVAILABLE", "cannot verify driving state; deletion blocked")


def _open_pinned_segment(root_fd: int, seg_name: str) -> int | None:
  try:
    st = os.stat(seg_name, dir_fd=root_fd, follow_symlinks=False)
  except FileNotFoundError:
    return None
  if stat_mod.S_ISLNK(st.st_mode):
    raise DashcamDeleteError(400, "SYMLINK_REJECTED", "symlink segment rejected")
  if not stat_mod.S_ISDIR(st.st_mode):
    return None
  dir_flags = os.O_RDONLY | getattr(os, "O_DIRECTORY", 0) | getattr(os, "O_NOFOLLOW", 0)
  try:
    return os.open(seg_name, dir_flags, dir_fd=root_fd)
  except FileNotFoundError:
    return None
  except OSError as exc:
    if exc.errno == errno.ELOOP:
      raise DashcamDeleteError(400, "SYMLINK_REJECTED", "symlink segment rejected") from exc
    if exc.errno == errno.ENOTDIR:
      return None
    raise


def _lock_is_live(st: os.stat_result, started_ns: int) -> bool:
  return st.st_mtime_ns >= started_ns or mtime_is_recent(st.st_mtime_ns, time.time_ns())


def _dir_has_live_lock(dir_fd: int, started_ns: int) -> bool:
  for name in os.listdir(dir_fd):
    if not name.endswith(".lock"):
      continue
    try:
      st = os.lstat(name, dir_fd=dir_fd)
    except OSError:
      return True
    if _lock_is_live(st, started_ns):
      return True
  return False


def _verify_live_delete_guards(
  seg_fd: int,
  dir_fd: int,
  route: str,
  initial_was_current: bool,
  started_ns: int,
  read_state: Callable[[], DriveRuntimeState],
) -> None:
  state = read_state()
  _check_delete_guards(state)
  if time.time_ns() < started_ns:
    raise DashcamDeleteError(409, "ACTIVE_ROUTE_BLOCKED", "clock moved backwards during deletion")
  if not initial_was_current and state.current_route and state.current_route == route:
    raise DashcamDeleteError(409, "ACTIVE_ROUTE_BLOCKED", "route became active during deletion")
  if _dir_has_live_lock(dir_fd, started_ns) or _dir_has_live_lock(seg_fd, started_ns):
    raise DashcamDeleteError(409, "ACTIVE_ROUTE_BLOCKED", "lock file appeared during deletion")


def _remove_dir_contents_fd(
  seg_fd: int,
  dir_fd: int,
  depth: int,
  route: str,
  initial_was_current: bool,
  started_ns: int,
  read_state: Callable[[], DriveRuntimeState],
  before_entry_delete: Callable[[], None] | None = None,
) -> int:
  if depth > MAX_TRAVERSAL_DEPTH:
    raise OSError("segment directory nesting depth exceeded")
  freed = 0
  dir_flags = os.O_RDONLY | getattr(os, "O_DIRECTORY", 0) | getattr(os, "O_NOFOLLOW", 0)
  try:
    names = os.listdir(dir_fd)
  except FileNotFoundError:
    return 0
  for name in names:
    if before_entry_delete is not None:
      before_entry_delete()
    _verify_live_delete_guards(seg_fd, dir_fd, route, initial_was_current, started_ns, read_state)
    try:
      st = os.stat(name, dir_fd=dir_fd, follow_symlinks=False)
    except FileNotFoundError:
      continue
    if st.st_mtime_ns > time.time_ns() or (name.endswith(".lock") and _lock_is_live(st, started_ns)):
      raise DashcamDeleteError(409, "ACTIVE_ROUTE_BLOCKED", "entry modified during deletion")
    if stat_mod.S_ISLNK(st.st_mode):
      raise DashcamDeleteError(400, "SYMLINK_REJECTED", "symlink inside segment directory rejected")
    if stat_mod.S_ISDIR(st.st_mode):
      expected_id = (st.st_dev, st.st_ino)
      try:
        child_fd = os.open(name, dir_flags, dir_fd=dir_fd)
      except FileNotFoundError:
        continue
      except OSError as exc:
        if exc.errno == errno.ELOOP:
          raise DashcamDeleteError(400, "SYMLINK_REJECTED", "symlink inside segment directory rejected") from exc
        raise
      try:
        child_st = os.fstat(child_fd)
        if (child_st.st_dev, child_st.st_ino) != expected_id:
          raise DashcamDeleteError(409, "ACTIVE_ROUTE_BLOCKED", "subdirectory changed concurrently")
        freed += _remove_dir_contents_fd(
          seg_fd,
          child_fd,
          depth + 1,
          route,
          initial_was_current,
          started_ns,
          read_state,
          before_entry_delete,
        )
      finally:
        os.close(child_fd)
      _verify_live_delete_guards(seg_fd, dir_fd, route, initial_was_current, started_ns, read_state)
      try:
        recheck_st = os.stat(name, dir_fd=dir_fd, follow_symlinks=False)
      except FileNotFoundError:
        continue
      if stat_mod.S_ISLNK(recheck_st.st_mode):
        raise DashcamDeleteError(400, "SYMLINK_REJECTED", "symlink inside segment directory rejected")
      if (recheck_st.st_dev, recheck_st.st_ino) != expected_id:
        raise DashcamDeleteError(409, "ACTIVE_ROUTE_BLOCKED", "subdirectory changed concurrently")
      try:
        os.rmdir(name, dir_fd=dir_fd)
      except FileNotFoundError:
        pass
      except OSError as exc:
        if exc.errno in (errno.ENOTEMPTY, errno.EEXIST):
          raise DashcamDeleteError(409, "ACTIVE_ROUTE_BLOCKED", "subdirectory modified concurrently during deletion") from exc
        raise
    else:
      size = int(st.st_size) if stat_mod.S_ISREG(st.st_mode) else 0
      try:
        os.unlink(name, dir_fd=dir_fd)
        freed += size
      except FileNotFoundError:
        pass
  return freed


def delete_dashcam_route(
  route: str,
  state_reader: Callable[[], DriveRuntimeState] | None = None,
  *,
  before_entry_delete: Callable[[], None] | None = None,
) -> dict:
  try:
    route = validate_route_name(route)
  except ValueError:
    raise DashcamDeleteError(400, "INVALID_ROUTE", "invalid route name") from None

  read_state = state_reader or (lambda: runtime_drive_state(None))

  with _delete_lock:
    initial_state = read_state()
    _check_delete_guards(initial_state)
    started_ns = time.time_ns()

    dir_flags = os.O_RDONLY | getattr(os, "O_DIRECTORY", 0)
    try:
      root_fd = os.open(DASHCAM_ROOT, dir_flags)
    except (FileNotFoundError, NotADirectoryError):
      raise DashcamDeleteError(404, "ROUTE_NOT_FOUND", "route not found") from None

    cache_dirty = False
    try:
      matched_names: list[str] = []
      for name in os.listdir(root_fd):
        kind = classify_route_entry(name, route)
        if kind == "valid":
          matched_names.append(name)
        elif kind == "invalid":
          raise DashcamDeleteError(400, "INVALID_ROUTE", "route contains invalid segment name")
      matched_names.sort()

      # Pass 1: Pre-flight inspection one segment at a time; immediately close each FD
      # and store only `(name, dev, ino)` so open FDs stay strictly O(depth).
      initial_is_current = bool(initial_state.current_route and initial_state.current_route == route)
      targets: list[tuple[str, int, int]] = []
      inspections = []
      for seg_name in matched_names:
        seg_fd = _open_pinned_segment(root_fd, seg_name)
        if seg_fd is None:
          continue
        try:
          st = os.fstat(seg_fd)
          inspections.append(inspect_segment_fd(seg_fd, reject_symlinks=True))
        except SymlinkRejectedError as exc:
          raise DashcamDeleteError(400, "SYMLINK_REJECTED", str(exc)) from None
        finally:
          os.close(seg_fd)
        targets.append((seg_name, st.st_dev, st.st_ino))

      if route_inspection_is_active(inspections, is_current_route=initial_is_current, now_ns=time.time_ns()):
        raise DashcamDeleteError(409, "ACTIVE_ROUTE_BLOCKED", "cannot delete currently recording route")

      if not targets:
        raise DashcamDeleteError(404, "ROUTE_NOT_FOUND", "route not found")

      cache_dirty = True
      deleted_segments = 0
      freed_bytes = 0
      for seg_name, expected_dev, expected_ino in targets:
        current_state = read_state()
        _check_delete_guards(current_state)

        seg_fd = _open_pinned_segment(root_fd, seg_name)
        if seg_fd is None:
          continue
        seg_freed = 0
        try:
          pinned_st = os.fstat(seg_fd)
          if (pinned_st.st_dev, pinned_st.st_ino) != (expected_dev, expected_ino):
            raise DashcamDeleteError(409, "ACTIVE_ROUTE_BLOCKED", "segment directory changed concurrently")
          try:
            _, has_lock, has_valid_rlog, latest_mtime = inspect_segment_fd(seg_fd, reject_symlinks=True)
          except SymlinkRejectedError as exc:
            raise DashcamDeleteError(400, "SYMLINK_REJECTED", str(exc)) from None
          is_current = bool(current_state.current_route and current_state.current_route == route)
          if inspection_is_active(
            has_lock,
            has_valid_rlog,
            latest_mtime,
            is_current_route=is_current,
            now_ns=time.time_ns(),
          ):
            raise DashcamDeleteError(409, "ACTIVE_ROUTE_BLOCKED", "cannot delete currently recording route")
          seg_freed = _remove_dir_contents_fd(
            seg_fd,
            seg_fd,
            0,
            route,
            initial_is_current,
            started_ns,
            read_state,
            before_entry_delete,
          )
        finally:
          os.close(seg_fd)

        _check_delete_guards(read_state())

        try:
          final_st = os.stat(seg_name, dir_fd=root_fd, follow_symlinks=False)
        except FileNotFoundError:
          freed_bytes += seg_freed
          continue
        if stat_mod.S_ISLNK(final_st.st_mode):
          raise DashcamDeleteError(400, "SYMLINK_REJECTED", "symlink segment rejected")
        if (final_st.st_dev, final_st.st_ino) != (expected_dev, expected_ino):
          raise DashcamDeleteError(409, "ACTIVE_ROUTE_BLOCKED", "segment directory changed concurrently")

        try:
          os.rmdir(seg_name, dir_fd=root_fd)
          deleted_segments += 1
          freed_bytes += seg_freed
        except FileNotFoundError:
          freed_bytes += seg_freed
        except OSError as exc:
          if exc.errno in (errno.ENOTEMPTY, errno.EEXIST):
            raise DashcamDeleteError(409, "ACTIVE_ROUTE_BLOCKED", "segment directory modified concurrently during deletion") from exc
          raise

      invalidate_route_cache()
      cache_dirty = False
      return {
        "ok": True,
        "route": route,
        "deletedSegments": deleted_segments,
        "freedBytes": freed_bytes,
        "storage": storage_info(),
      }
    finally:
      try:
        os.close(root_fd)
      except OSError:
        pass
      if cache_dirty:
        invalidate_route_cache()


def route_with_segment_page(
  entry: dict,
  segment_offset: int = 0,
  segment_limit: int = DASHCAM_SEGMENT_LIMIT_DEFAULT,
  sort: str = "asc",
  runtime_state: DriveRuntimeState | None = None,
  unfiltered_segments: list[str] | None = None,
  top_level_entries: list[str] | None = None,
) -> dict:
  # NOTE: this stat()s the qcamera files for the page's segments (plus the route
  # head/tail for the time range), so it must run off the event loop — callers
  # invoke it inside asyncio.to_thread.
  segments_asc = list(entry.get("segmentFolders") or [])  # ascending by segment index
  total = len(segments_asc)
  offset = max(0, min(segment_offset, total))
  limit = max(1, min(DASHCAM_SEGMENT_LIMIT_MAX, segment_limit))
  end = min(offset + limit, total)

  # Map the requested display window back to an ascending slice so we only stat
  # the segments actually returned. "desc" shows newest-first, i.e. the tail of
  # the ascending list.
  if sort == "desc":
    asc_start = max(0, total - end)
    asc_end = max(0, total - offset)
  else:
    asc_start = offset
    asc_end = end
  page_asc = segments_asc[asc_start:asc_end]
  seed = segments_asc[asc_start - 1] if asc_start > 0 else None
  page_times = compute_segment_times(page_asc, seed_segment=seed)
  page_segments = list(reversed(page_asc)) if sort == "desc" else page_asc

  route_start, route_end = route_time_bounds(segments_asc)
  state = runtime_state or DriveRuntimeState()
  route_id = str(entry.get("route") or "")
  full_segments = unfiltered_segments if unfiltered_segments is not None else segments_asc
  try:
    validate_route_name(route_id)
    valid_name = all(is_matching_segment_name(seg, route_id) for seg in full_segments)
  except ValueError:
    valid_name = False
  is_current = bool(state.current_route and state.current_route == route_id)
  has_invalid_top_level, is_active, unsafe_reason = _route_delete_status(
    route_id,
    full_segments,
    top_level_entries=top_level_entries,
    is_current_route=is_current,
  )
  valid_name = bool(valid_name and not has_invalid_top_level)
  deletable = bool(
    valid_name
    and not state.state_unavailable
    and not state.is_onroad
    and not is_active
    and unsafe_reason is None
  )
  if state.is_onroad:
    delete_block_reason = "onroad"
  elif state.state_unavailable:
    delete_block_reason = "state_unavailable"
  elif is_active:
    delete_block_reason = "active_route"
  elif not valid_name:
    delete_block_reason = "invalid_route"
  elif unsafe_reason is not None:
    delete_block_reason = unsafe_reason
  else:
    delete_block_reason = None

  result = dict(entry)
  result["segmentFolders"] = page_segments
  result["segmentTimes"] = {
    segment: page_times[segment]
    for segment in page_segments
    if segment in page_times
  }
  result["segmentCount"] = int(entry.get("segmentCount") or total)
  result["segmentOffset"] = offset
  result["segmentLimit"] = limit
  result["segmentsNextOffset"] = end if end < total else None
  result["segmentsHasMore"] = end < total
  result["routeStartEpoch"] = route_start
  result["routeEndEpoch"] = route_end
  result["latestModifiedEpoch"] = route_end
  result["latestModifiedLabel"] = relative_time(route_end)
  result["sizeBytes"] = route_size_bytes(full_segments)
  result["preserved"] = route_has_preserve(full_segments)
  result["isActive"] = is_active
  result["deletable"] = deletable
  result["deleteBlockReason"] = delete_block_reason
  return result


def find_dashcam_route(routes: list[dict], route: str) -> dict | None:
  if not route or "/" in route or "\\" in route or route in (".", ".."):
    return None
  for entry in routes:
    if entry.get("route") == route:
      return entry
  return None


def _routes_page_payload(
  offset: int,
  limit: int,
  segment_limit: int,
  sort: str,
  runtime_state: DriveRuntimeState | None = None,
) -> dict:
  """Build the /api/dashcam/routes response. Runs in a worker thread because the
  cheap name-only index build and the per-page segment stat()s both touch disk."""
  state = runtime_state if runtime_state is not None else runtime_drive_state(None)
  routes = visible_dashcam_routes(offroad=not state.is_onroad and not state.state_unavailable)
  total = len(routes)
  end = min(offset + limit, total)
  page_slice = routes[offset:end]
  wanted = {str(entry.get("route") or "") for entry in page_slice}
  unfiltered_by_route: dict[str, list[str]] = {}
  if wanted:
    for entry in cached_dashcam_routes():
      key = str(entry.get("route") or "")
      if key in wanted:
        unfiltered_by_route[key] = list(entry.get("segmentFolders") or [])
  top_level_entries = _read_realdata_top_level_entries() if page_slice else []
  return {
    "ok": True,
    "routes": [
      route_with_segment_page(
        entry,
        0,
        segment_limit,
        sort,
        runtime_state=state,
        unfiltered_segments=unfiltered_by_route.get(str(entry.get("route") or "")),
        top_level_entries=top_level_entries,
      )
      for entry in page_slice
    ],
    "isOnroad": state.is_onroad,
    "driveStateUnavailable": state.state_unavailable,
    "currentRoute": state.current_route,
    "storage": storage_info(),
    "root": DASHCAM_ROOT,
    "offset": offset,
    "limit": limit,
    "segmentLimit": segment_limit,
    "total": total,
    "nextOffset": end if end < total else None,
    "hasMore": end < total,
  }


async def api_dashcam_route_delete(request: web.Request) -> web.Response:
  route = request.match_info.get("route", "")
  try:
    payload = await asyncio.to_thread(
      delete_dashcam_route,
      route,
      lambda: runtime_drive_state(request),
    )
    return web.json_response(payload)
  except DashcamDeleteError as e:
    return web.json_response(
      {"ok": False, "error": e.message, "error_code": e.error_code},
      status=e.status,
    )
  except Exception as e:
    return web.json_response({"ok": False, "error": str(e)}, status=500)


async def api_dashcam_routes(request: web.Request) -> web.Response:
  try:
    offset = bounded_query_int(request, "offset", 0, DASHCAM_OFFSET_MAX)
    limit = bounded_query_int(request, "limit", DASHCAM_ROUTE_LIMIT_DEFAULT, DASHCAM_ROUTE_LIMIT_MAX)
    segment_limit = bounded_query_int(
      request,
      "segment_limit",
      DASHCAM_SEGMENT_LIMIT_DEFAULT,
      DASHCAM_SEGMENT_LIMIT_MAX,
    )
    sort = normalized_sort(request)
    state = await asyncio.to_thread(runtime_drive_state, request)
    payload = await asyncio.to_thread(_routes_page_payload, offset, limit, segment_limit, sort, state)
    return web.json_response(payload)
  except Exception as e:
    return web.json_response({"ok": False, "error": str(e)}, status=500)


def _segments_page_payload(route: str, offset: int, limit: int, sort: str, state: DriveRuntimeState) -> dict | None:
  """Build the /api/dashcam/segments response, or None when the route is gone.
  Runs in a worker thread for the same disk-access reason as the routes page."""
  routes = visible_dashcam_routes(offroad=not state.is_onroad and not state.state_unavailable)
  entry = find_dashcam_route(routes, route)
  if not entry:
    return None
  page = route_with_segment_page(entry, offset, limit, sort)
  return {
    "ok": True,
    "route": route,
    "segments": page["segmentFolders"],
    "segmentTimes": page["segmentTimes"],
    "offset": page["segmentOffset"],
    "limit": page["segmentLimit"],
    "total": page["segmentCount"],
    "nextOffset": page["segmentsNextOffset"],
    "hasMore": page["segmentsHasMore"],
  }


async def api_dashcam_segments(request: web.Request) -> web.Response:
  try:
    route = request.match_info.get("route", "")
    offset = bounded_query_int(request, "offset", 0, DASHCAM_OFFSET_MAX)
    limit = bounded_query_int(request, "limit", DASHCAM_SEGMENT_LIMIT_DEFAULT, DASHCAM_SEGMENT_LIMIT_MAX)
    sort = normalized_sort(request)
    def build_payload():
      return _segments_page_payload(route, offset, limit, sort, runtime_drive_state(request))

    payload = await asyncio.to_thread(build_payload)
    if payload is None:
      return web.json_response({"ok": False, "error": "route not found"}, status=404)
    return web.json_response(payload)
  except Exception as e:
    return web.json_response({"ok": False, "error": str(e)}, status=500)


async def api_dashcam_report(request: web.Request) -> web.Response:
  try:
    route = request.match_info.get("route", "")
    prefer_rlog = request.query.get("source", "rlog") != "qlog"
    report = await asyncio.to_thread(build_route_report, route, prefer_rlog)
    status = 200 if report.get("ok") else 404
    return web.json_response(report, status=status)
  except Exception as e:
    return web.json_response({"ok": False, "error": str(e)}, status=500)


async def api_dashcam_summary_source(request: web.Request) -> web.Response:
  """Describe route logs for client-side summary analysis without parsing them."""
  try:
    route = request.match_info.get("route", "")

    def build_payload():
      entry = find_dashcam_route(visible_dashcam_routes(), route)
      if entry is None:
        return None
      return build_route_summary_source(route, list(entry.get("segmentFolders") or []))

    payload = await asyncio.to_thread(build_payload)
    if payload is None:
      return web.json_response({"ok": False, "error": "route not found"}, status=404)
    return web.json_response(payload, headers={"Cache-Control": "no-store"})
  except web.HTTPException as e:
    return web.json_response({"ok": False, "error": e.text or e.reason}, status=e.status)
  except Exception:
    return web.json_response({"ok": False, "error": "summary source unavailable"}, status=500)


async def api_dashcam_recent_segments(request: web.Request) -> web.Response:
  try:
    limit = int(request.query.get("limit", "") or 0)
  except (TypeError, ValueError):
    limit = 0
  if limit not in DASHCAM_RECENT_UPLOAD_LIMITS:
    return web.json_response({"ok": False, "error": "limit must be one of 2, 5, 10"}, status=400)
  try:
    segments = await asyncio.to_thread(recent_completed_dashcam_segments, limit)
    return web.json_response({
      "ok": True,
      "requested": limit,
      "count": len(segments),
      "segments": segments,
    })
  except Exception as e:
    return web.json_response({"ok": False, "error": str(e)}, status=500)


async def api_dashcam_thumbnail(request: web.Request) -> web.StreamResponse:
  segment = request.match_info.get("segment", "")
  path = await asyncio.to_thread(ensure_thumbnail, segment)
  return web.FileResponse(path, headers={"Cache-Control": "public, max-age=86400"})


async def api_dashcam_preview(request: web.Request) -> web.StreamResponse:
  segment = request.match_info.get("segment", "")
  path = await asyncio.to_thread(ensure_preview, segment)
  return web.FileResponse(path, headers={"Cache-Control": "public, max-age=86400"})


async def api_dashcam_video(request: web.Request) -> web.StreamResponse:
  segment = request.match_info.get("segment", "")
  path, content_type = await asyncio.to_thread(browser_video, segment)
  headers = {
    "Content-Type": content_type,
    "Cache-Control": "private, max-age=3600",
  }
  if request.query.get("download"):
    ext = os.path.splitext(path)[1] or ".mp4"
    headers["Content-Disposition"] = f'attachment; filename="{segment}{ext}"'
  return web.FileResponse(path, headers=headers)


async def api_dashcam_replay_source(request: web.Request) -> web.Response:
  """Return only cheap filesystem metadata for client-side replay processing."""
  try:
    payload = client_replay_source_description(request.match_info.get("segment", ""))
    return web.json_response(payload, headers={"Cache-Control": "no-store"})
  except web.HTTPException as e:
    return web.json_response({"ok": False, "error": e.text or e.reason}, status=e.status, headers={"Cache-Control": "no-store"})
  except Exception as e:
    return web.json_response({"ok": False, "error": str(e)}, status=500, headers={"Cache-Control": "no-store"})


async def api_dashcam_replay_source_file(request: web.Request) -> web.StreamResponse:
  """Stream an untouched replay input; no LogReader, decompression, or ffmpeg."""
  segment = safe_segment(request.match_info.get("segment", ""))
  segment_path = segment_dir(segment)
  kind = (request.match_info.get("kind", "") or "").strip()
  if kind == "rlog":
    path, name = source_rlog(segment_path)
    content_type = "application/zstd" if name.endswith(".zst") else (
      "application/x-bzip2" if name.endswith(".bz2") else "application/octet-stream"
    )
  elif kind == "qlog":
    path, name = source_qlog(segment_path)
    content_type = "application/zstd" if name.endswith(".zst") else (
      "application/x-bzip2" if name.endswith(".bz2") else "application/octet-stream"
    )
  elif kind == "video":
    path, name = source_video(segment_path)
    content_type = "video/mp4" if name.endswith(".mp4") else "video/mp2t"
  else:
    raise web.HTTPNotFound(text="replay source not found")
  return web.FileResponse(path, headers={
    "Content-Type": content_type,
    "Cache-Control": "no-store",
    "X-Content-Type-Options": "nosniff",
  })


async def api_dashcam_download(request: web.Request) -> web.StreamResponse:
  segment = request.match_info.get("segment", "")
  kind = (request.match_info.get("kind", "") or "").strip()
  segment_path = segment_dir(segment)
  allowed = {
    "qcamera": ("qcamera.ts", "qcamera.mp4"),
    "rlog": ("rlog.zst", "rlog.bz2", "rlog"),
    "qlog": ("qlog.zst", "qlog.bz2", "qlog"),
  }
  for name in allowed.get(kind, ()):
    path = os.path.join(segment_path, name)
    if os.path.isfile(path):
      mime = mimetypes.guess_type(path)[0] or "application/octet-stream"
      return web.FileResponse(
        path,
        headers={
          "Content-Type": mime,
          "Content-Disposition": f'attachment; filename="{segment}--{name}"',
        },
      )
  raise web.HTTPNotFound(text="artifact not found")


async def api_dashcam_upload_summary(request: web.Request) -> web.Response:
  try:
    segments, include_all_files = await request_upload_segments(request)

    summaries = []
    for segment in segments:
      segment_path = segment_dir(segment)
      files = await asyncio.to_thread(segment_file_summary, segment_path, include_all_files)
      total_size = sum(int(item.get("size") or 0) for item in files)
      summaries.append({
        "segment": segment,
        "route": route_name(segment),
        "segmentIndex": segment_index(segment),
        "files": files,
        "totalSize": total_size,
        "totalSizeLabel": file_size_label(total_size),
      })
    return web.json_response({"ok": True, "summaries": summaries})
  except web.HTTPException as e:
    return web.json_response({"ok": False, "error": e.text or e.reason}, status=e.status)
  except Exception as e:
    return web.json_response({"ok": False, "error": str(e)}, status=500)


async def api_dashcam_upload(request: web.Request) -> web.Response:
  try:
    segments, include_all_files = await request_upload_segments(request)
    return web.json_response(await upload_jobs.run_upload_segments(segments, include_all_files=include_all_files))
  except web.HTTPException as e:
    return web.json_response({"ok": False, "error": e.text or e.reason}, status=e.status)
  except Exception as e:
    return web.json_response({"ok": False, "error": str(e)}, status=500)


async def api_dashcam_upload_start(request: web.Request) -> web.Response:
  try:
    segments, include_all_files = await request_upload_segments(request)
    running = upload_jobs.running_job()
    if running:
      return web.json_response({
        "ok": False,
        "error": "upload already running",
        "job_id": running.get("id"),
        "job": upload_jobs.snapshot(running),
      }, status=409)
    job = upload_jobs.create_job(segments, include_all_files=include_all_files)
    upload_jobs.start_job(job)
    return web.json_response({"ok": True, "job_id": job["id"], "status": job["status"]})
  except web.HTTPException as e:
    return web.json_response({"ok": False, "error": e.text or e.reason}, status=e.status)
  except Exception as e:
    return web.json_response({"ok": False, "error": str(e)}, status=500)


async def api_dashcam_upload_test(request: web.Request) -> web.Response:
  try:
    base_url, token = upload.upload_target_settings()
    result = await check_web_upload_health(base_url, token)
    if result.get("ok") and not token:
      await create_web_upload_session(base_url, upload.current_upload_metadata(), "test")
      result["session"] = "automatic"
    status = 200 if result.get("ok") else 502
    return web.json_response({"target": "web", "url": base_url, **result}, status=status)
  except Exception as e:
    return web.json_response({"ok": False, "error": str(e)}, status=500)


async def api_dashcam_upload_job(request: web.Request) -> web.Response:
  job_id = (request.query.get("id") or request.match_info.get("job_id") or "").strip()
  if not job_id:
    return web.json_response({"ok": False, "error": "missing job id"}, status=400)
  upload_jobs.expire_stale_jobs()
  job = upload_jobs.jobs().get(job_id)
  if not job:
    return web.json_response({"ok": False, "error": "job not found"}, status=404)
  return web.json_response(upload_jobs.snapshot(job))


async def api_dashcam_upload_cancel(request: web.Request) -> web.Response:
  try:
    body = await request.json()
  except Exception:
    body = {}
  job_id = str(body.get("id") or body.get("job_id") or "").strip()
  if not job_id:
    return web.json_response({"ok": False, "error": "missing job id"}, status=400)
  result = upload_jobs.cancel_job(job_id)
  status = 200 if result.get("ok") else 404
  return web.json_response(result, status=status)


async def api_dashcam_read_state(request: web.Request) -> web.Response:
  state = await asyncio.to_thread(read_dashcam_read_state)
  return web.json_response({"ok": True, **state})


async def api_dashcam_read_state_update(request: web.Request) -> web.Response:
  try:
    body = await request.json()
  except Exception:
    body = {}
  if not isinstance(body, dict):
    return web.json_response({"ok": False, "error": "bad request"}, status=400)
  try:
    state = await asyncio.to_thread(write_dashcam_recent_segment, body.get("recentSegment"))
  except ValueError as e:
    return web.json_response({"ok": False, "error": str(e)}, status=400)
  return web.json_response({"ok": True, **state})


def register(app: web.Application) -> None:
  app.router.add_get("/api/dashcam/routes", api_dashcam_routes)
  app.router.add_delete("/api/dashcam/routes/{route:.+}", api_dashcam_route_delete)
  app.router.add_get("/api/dashcam/read-state", api_dashcam_read_state)
  app.router.add_post("/api/dashcam/read-state", api_dashcam_read_state_update)
  app.router.add_get("/api/dashcam/segments/{route}", api_dashcam_segments)
  app.router.add_get("/api/dashcam/report/{route}", api_dashcam_report)
  app.router.add_get("/api/dashcam/summary-source/{route}", api_dashcam_summary_source)
  app.router.add_get("/api/dashcam/recent", api_dashcam_recent_segments)
  app.router.add_get("/api/dashcam/thumbnail/{segment}", api_dashcam_thumbnail)
  app.router.add_get("/api/dashcam/preview/{segment}", api_dashcam_preview)
  app.router.add_get("/api/dashcam/video/{segment}", api_dashcam_video)
  app.router.add_get("/api/dashcam/replay-source/{segment}", api_dashcam_replay_source)
  app.router.add_get("/api/dashcam/replay-source/{segment}/{kind}", api_dashcam_replay_source_file)
  app.router.add_get("/api/dashcam/download/{segment}/{kind}", api_dashcam_download)
  app.router.add_post("/api/dashcam/upload/summary", api_dashcam_upload_summary)
  app.router.add_post("/api/dashcam/upload/test", api_dashcam_upload_test)
  app.router.add_post("/api/dashcam/upload/start", api_dashcam_upload_start)
  app.router.add_get("/api/dashcam/upload/job", api_dashcam_upload_job)
  app.router.add_post("/api/dashcam/upload/cancel", api_dashcam_upload_cancel)
  app.router.add_post("/api/dashcam/upload", api_dashcam_upload)
