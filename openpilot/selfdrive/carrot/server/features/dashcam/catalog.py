import errno
import os
import re
import stat as stat_mod
import threading
import time
from typing import Any

from aiohttp import web

from ...config import DASHCAM_ROOT
from .paths import (
  file_size_label,
  route_date_label,
  segment_index,
)


DASHCAM_SEGMENT_SECONDS = 60
QCAMERA_UPLOAD_NAMES = ("qcamera.ts", "qcamera.mp4")
RLOG_SOURCE_NAMES = ("rlog.zst", "rlog.bz2", "rlog")
QLOG_SOURCE_NAMES = ("qlog.zst", "qlog.bz2", "qlog")
UPLOAD_SOURCE_GROUPS = (
  ("qcamera", QCAMERA_UPLOAD_NAMES),
  ("rlog", RLOG_SOURCE_NAMES),
)
_MODERN_ROUTE_PATTERN = re.compile(r"^([0-9a-fA-F]{8})--([0-9a-fA-F]{10})$")

# A finished segment's recording end time never changes, so once we've stat'd a
# segment's qcamera file we can reuse the epoch on every later list view and
# pagination step (0 disk touches on repeat). The cache is dropped whenever the
# route set changes (a segment added/removed) via invalidate_segment_time_cache,
# which the route cache calls on every rebuild — that also clears the entry for
# the one segment that was still recording when first seen. Missing/empty videos
# (epoch <= 0) are never cached so a just-created segment is re-checked cheaply.
MAX_CACHED_SEGMENT_SIZES = 1024
MAX_CACHED_END_EPOCHS = 1024
_end_epoch_cache: dict[str, int] = {}
_segment_size_cache: dict[str, int] = {}
_cache_generation = 0
_end_epoch_cache_lock = threading.Lock()
ACTIVE_INCOMPLETE_WINDOW_SECS = 120.0
PRESERVE_ATTR_NAME = "user.preserve"


def invalidate_segment_time_cache() -> None:
  global _end_epoch_cache, _segment_size_cache, _cache_generation
  with _end_epoch_cache_lock:
    _cache_generation += 1
    _end_epoch_cache = {}
    _segment_size_cache = {}


def source_video_end_epoch(segment_dir_path: str) -> int:
  """Return the recording file's latest write time.

  qcamera.ts is the canonical logger output. Prefer it over a later-created MP4
  so browser conversion or other post-processing does not move the timestamp.
  """
  for name in ("qcamera.ts", "qcamera.mp4"):
    path = os.path.join(segment_dir_path, name)
    try:
      if os.path.isfile(path) and os.path.getsize(path) > 0:
        return int(os.stat(path, follow_symlinks=False).st_mtime)
    except OSError:
      continue
  return 0


def source_video(segment_dir_path: str) -> tuple[str, str]:
  # Prefer MP4 for browser playback, but keep TS as the canonical logger output.
  for name in ("qcamera.mp4", "qcamera.ts"):
    path = os.path.join(segment_dir_path, name)
    if os.path.isfile(path) and os.path.getsize(path) > 0:
      return path, name
  raise web.HTTPNotFound(text="qcamera video not found")


def source_rlog(segment_dir_path: str) -> tuple[str, str]:
  """Return the canonical recorded log without parsing or decompressing it."""
  for name in RLOG_SOURCE_NAMES:
    path = os.path.join(segment_dir_path, name)
    if os.path.isfile(path) and os.path.getsize(path) > 0:
      return path, name
  raise web.HTTPNotFound(text="rlog not found")


def source_qlog(segment_dir_path: str) -> tuple[str, str]:
  """Return the reduced-frequency recorded log without parsing it."""
  for name in QLOG_SOURCE_NAMES:
    path = os.path.join(segment_dir_path, name)
    if os.path.isfile(path) and os.path.getsize(path) > 0:
      return path, name
  raise web.HTTPNotFound(text="qlog not found")


def route_creation_key(route: str) -> tuple[int, int, str, str]:
  """Stable logger creation order for modern and legacy route identifiers.

  Modern loggerd routes start with an eight-digit hexadecimal RouteCount and a
  random suffix (for example ``0000000d--c4ed939d0d``). RouteCount, not the
  random suffix or a filesystem timestamp, is the creation sequence. Legacy
  date-based identifiers retain lexical chronological ordering.
  """
  value = str(route or "")
  match = _MODERN_ROUTE_PATTERN.fullmatch(value)
  if match:
    return (1, int(match.group(1), 16), "", value)
  return (0, 0, value, value)


def segment_creation_key(segment: str) -> tuple[int, int, str, str, int, str]:
  parts = str(segment or "").split("--")
  route = "--".join(parts[:-1]) if len(parts) >= 2 else str(segment or "")
  return (*route_creation_key(route), segment_index(segment), str(segment or ""))


def segment_is_complete(segment: str) -> bool:
  """Return true only for an unlocked segment with a finalized log source."""
  segment_path = os.path.join(DASHCAM_ROOT, str(segment or ""))
  has_rlog = False
  try:
    with os.scandir(segment_path) as entries:
      for entry in entries:
        if entry.name.endswith(".lock"):
          return False
        if entry.name not in RLOG_SOURCE_NAMES:
          continue
        try:
          if entry.is_file(follow_symlinks=False) and entry.stat(follow_symlinks=False).st_size > 0:
            has_rlog = True
        except OSError:
          continue
  except OSError:
    return False
  return has_rlog


def build_routes() -> list[dict[str, Any]]:
  """Enumerate routes/segments from the top-level directory only.

  This is deliberately a NAME-ONLY index: it never stat()s the per-segment
  qcamera files. On the device the recording directory can hold thousands of
  1-minute segment folders, and stat-ing every segment just to list routes cost
  one syscall per segment (seconds on eMMC/NVMe). Segment recording times are
  hydrated lazily for the visible page only (see compute_segment_times /
  route_time_bounds, consumed by routes.route_with_segment_page).

  Modern route folders encode loggerd's increasing RouteCount; older folders
  encode their date. Both are ordered by route_creation_key without touching
  per-segment timestamps.
  """
  if not os.path.isdir(DASHCAM_ROOT):
    return []

  route_segments: dict[str, list[str]] = {}
  with os.scandir(DASHCAM_ROOT) as it:
    for entry in it:
      try:
        # entry.is_dir() uses the readdir d_type on Linux, so this stays a pure
        # directory read with no extra stat syscall per segment.
        if not entry.is_dir(follow_symlinks=False) or "--" not in entry.name:
          continue
        parts = entry.name.split("--")
        if len(parts) < 2 or not parts[-1].isdigit():
          continue
        route = "--".join(parts[:-1])
        route_segments.setdefault(route, []).append(entry.name)
      except Exception:
        continue

  routes: list[dict[str, Any]] = []
  for route, segments in route_segments.items():
    sorted_segments = sorted(segments, key=lambda s: (segment_index(s), s))
    routes.append({
      "route": route,
      "title": route.lstrip("0") or route,
      "dateLabel": route_date_label(route),
      "segmentFolders": sorted_segments,
      "segmentCount": len(sorted_segments),
    })
  routes.sort(key=lambda r: route_creation_key(r.get("route", "")), reverse=True)
  return routes


def _segment_end_epoch_by_name(segment_name: str) -> int:
  """Recording end epoch for a single segment. Memoized with fixed cap and generation guard."""
  with _end_epoch_cache_lock:
    gen = _cache_generation
    cached = _end_epoch_cache.get(segment_name)
  if cached is not None:
    return cached
  epoch = source_video_end_epoch(os.path.join(DASHCAM_ROOT, segment_name))
  if epoch > 0:
    with _end_epoch_cache_lock:
      if _cache_generation == gen and (segment_name in _end_epoch_cache or len(_end_epoch_cache) < MAX_CACHED_END_EPOCHS):
        _end_epoch_cache[segment_name] = epoch
  return epoch


def compute_segment_times(
  segments_asc: list[str],
  seed_segment: str | None = None,
) -> dict[str, dict[str, int]]:
  """Build {segment: {startEpoch, endEpoch}} for the given ascending-ordered
  segments, stat-ing ONLY those segments (plus an optional preceding seed so the
  contiguity chain survives a page boundary). Cost is O(len(segments)) stats,
  independent of how much footage is stored on the device.

  Segments whose video file is missing or empty (end epoch <= 0, e.g. a segment
  still being recorded) are simply omitted from the result; callers already
  tolerate a missing time entry.
  """
  times: dict[str, dict[str, int]] = {}
  previous_index: int | None = None
  previous_end = 0

  if seed_segment:
    seed_end = _segment_end_epoch_by_name(seed_segment)
    if seed_end > 0:
      previous_index = segment_index(seed_segment)
      previous_end = seed_end

  for name in segments_asc:
    index = segment_index(name)
    end_epoch = _segment_end_epoch_by_name(name)
    if end_epoch <= 0:
      previous_index = None
      previous_end = 0
      continue
    contiguous = (
      previous_end > 0
      and end_epoch >= previous_end
      and previous_index is not None
      and index == previous_index + 1
    )
    start_epoch = previous_end if contiguous else end_epoch - DASHCAM_SEGMENT_SECONDS
    start_epoch = max(0, min(start_epoch, end_epoch))
    times[name] = {"startEpoch": start_epoch, "endEpoch": end_epoch}
    previous_index = index
    previous_end = end_epoch
  return times


def route_time_bounds(segments_asc: list[str]) -> tuple[int, int]:
  """(routeStartEpoch, routeEndEpoch) for a route using only its first and last
  segment — two stats per route regardless of segment count. The first segment
  is never contiguous, so its start is approximated as end - 60s (same rule the
  full chain uses for a non-contiguous head)."""
  if not segments_asc:
    return 0, 0
  first = segments_asc[0]
  last = segments_asc[-1]
  first_end = _segment_end_epoch_by_name(first)
  last_end = first_end if last == first else _segment_end_epoch_by_name(last)
  route_start = max(0, first_end - DASHCAM_SEGMENT_SECONDS) if first_end > 0 else 0
  route_end = last_end if last_end > 0 else 0
  return route_start, route_end


def segment_file_summary(segment_dir_path: str, include_all_files: bool = False) -> list[dict[str, Any]]:
  """Return the original files selected for a segment upload.

  Upload exactly one qcamera source and one rlog source. Prefer logger output
  over browser-oriented derivatives unless all files are explicitly requested.
  An rlog is required because the uploaded segment cannot be
  analyzed without it; qcamera is optional so log-only segments remain useful.
  """
  out: list[dict[str, Any]] = []
  for kind, names in UPLOAD_SOURCE_GROUPS:
    for name in names:
      path = os.path.join(segment_dir_path, name)
      try:
        if not os.path.isfile(path):
          continue
        size = os.path.getsize(path)
      except OSError:
        continue
      if size <= 0:
        continue
      out.append({
        "kind": kind,
        "name": name,
        "size": size,
        "sizeLabel": file_size_label(size),
      })
      break
  if not any(item["kind"] == "rlog" for item in out):
    raise web.HTTPNotFound(text="rlog not found")
  if include_all_files:
    out = []
    with os.scandir(segment_dir_path) as entries:
      for entry in sorted(entries, key=lambda item: item.name):
        if not entry.is_file(follow_symlinks=False):
          continue
        size = entry.stat(follow_symlinks=False).st_size
        out.append({
          "kind": entry.name.split(".", 1)[0],
          "name": entry.name,
          "size": size,
          "sizeLabel": file_size_label(size),
        })
  return out


def segment_dir_regular_bytes(segment_dir_path: str) -> int:
  total = 0
  stack = [segment_dir_path]
  while stack:
    current = stack.pop()
    try:
      with os.scandir(current) as entries:
        for entry in entries:
          try:
            if entry.is_symlink():
              continue
            if entry.is_dir(follow_symlinks=False):
              stack.append(entry.path)
            elif entry.is_file(follow_symlinks=False):
              total += int(entry.stat(follow_symlinks=False).st_size)
          except OSError:
            continue
    except OSError:
      continue
  return total


def segment_size_bytes(segment: str) -> int:
  with _end_epoch_cache_lock:
    gen = _cache_generation
    cached = _segment_size_cache.get(segment)
  if cached is not None:
    return cached
  path = os.path.join(DASHCAM_ROOT, segment)
  size = segment_dir_regular_bytes(path)
  if size > 0 and segment_is_complete(segment):
    with _end_epoch_cache_lock:
      if _cache_generation == gen and (segment in _segment_size_cache or len(_segment_size_cache) < MAX_CACHED_SEGMENT_SIZES):
        _segment_size_cache[segment] = size
  return size


def route_size_bytes(segments: list[str]) -> int:
  return sum(segment_size_bytes(segment) for segment in segments)


def segment_has_preserve(segment: str) -> bool:
  path = os.path.join(DASHCAM_ROOT, segment)
  try:
    value = os.getxattr(path, PRESERVE_ATTR_NAME, follow_symlinks=False)
    return value == b"1"
  except (AttributeError, OSError):
    return False


def route_has_preserve(segments: list[str]) -> bool:
  return any(segment_has_preserve(segment) for segment in segments)


class SymlinkRejectedError(Exception):
  pass


MAX_TRAVERSAL_DEPTH = 32


def inspect_segment_fd(seg_fd: int, *, reject_symlinks: bool = False) -> tuple[int, bool, bool, float | None]:
  """Inspect a segment directory pinned by `seg_fd` using dir_fd-relative syscalls only.
  Returns `(total_bytes, has_lock, has_valid_rlog, latest_mtime)`.
  Open FDs are strictly bounded by O(depth).
  Includes the segment directory's own mtime so freshly created empty dirs are protected.
  """
  root_stat = os.fstat(seg_fd)
  state = {
    "total_bytes": 0,
    "has_lock": False,
    "has_valid_rlog": False,
    "latest_mtime": root_stat.st_mtime,
  }
  dir_flags = os.O_RDONLY | getattr(os, "O_DIRECTORY", 0) | getattr(os, "O_NOFOLLOW", 0)

  def _walk(current_fd: int, is_top_level: bool, depth: int) -> None:
    if depth > MAX_TRAVERSAL_DEPTH:
      raise OSError("segment directory nesting depth exceeded")
    try:
      names = os.listdir(current_fd)
    except FileNotFoundError:
      return
    for name in names:
      try:
        st = os.stat(name, dir_fd=current_fd, follow_symlinks=False)
      except FileNotFoundError:
        continue
      mode = st.st_mode
      if stat_mod.S_ISLNK(mode):
        if reject_symlinks:
          raise SymlinkRejectedError("symlink inside segment directory rejected")
        continue
      if name.endswith(".lock"):
        state["has_lock"] = True
      if st.st_mtime > state["latest_mtime"]:
        state["latest_mtime"] = st.st_mtime
      if stat_mod.S_ISDIR(mode):
        try:
          child_fd = os.open(name, dir_flags, dir_fd=current_fd)
        except FileNotFoundError:
          continue
        except OSError as exc:
          if exc.errno == errno.ELOOP and reject_symlinks:
            raise SymlinkRejectedError("symlink inside segment directory rejected") from exc
          if exc.errno in (errno.ELOOP, errno.ENOTDIR):
            continue
          raise
        try:
          _walk(child_fd, False, depth + 1)
        finally:
          os.close(child_fd)
      elif stat_mod.S_ISREG(mode):
        state["total_bytes"] += int(st.st_size)
        if is_top_level and st.st_size > 0 and name in RLOG_SOURCE_NAMES:
          state["has_valid_rlog"] = True

  _walk(seg_fd, True, 0)
  return (
    state["total_bytes"],
    state["has_lock"],
    state["has_valid_rlog"],
    state["latest_mtime"],
  )


def inspection_is_active(
  has_lock: bool,
  has_valid_rlog: bool,
  latest_mtime: float | None,
  *,
  is_current_route: bool = False,
  now: float | None = None,
) -> bool:
  if has_lock:
    return True
  current_time = time.time() if now is None else now
  recent = latest_mtime is not None and (current_time - latest_mtime) < ACTIVE_INCOMPLETE_WINDOW_SECS
  if not has_valid_rlog and recent:
    return True
  if is_current_route and (not has_valid_rlog or recent):
    return True
  return False


def inspect_segment_delete_status(
  segment_dir_path: str,
  *,
  is_current_route: bool = False,
  now: float | None = None,
) -> str:
  """Return 'deletable', 'active', 'symlink_rejected', or 'uninspectable'."""
  try:
    st = os.lstat(segment_dir_path)
  except OSError:
    return "uninspectable"
  if stat_mod.S_ISLNK(st.st_mode):
    return "symlink_rejected"
  if not stat_mod.S_ISDIR(st.st_mode):
    return "uninspectable"
  dir_flags = os.O_RDONLY | getattr(os, "O_DIRECTORY", 0) | getattr(os, "O_NOFOLLOW", 0)
  try:
    seg_fd = os.open(segment_dir_path, dir_flags)
  except OSError as exc:
    if exc.errno == errno.ELOOP:
      return "symlink_rejected"
    return "uninspectable"
  try:
    _, has_lock, has_valid_rlog, latest_mtime = inspect_segment_fd(seg_fd, reject_symlinks=True)
    if inspection_is_active(
      has_lock,
      has_valid_rlog,
      latest_mtime,
      is_current_route=is_current_route,
      now=now,
    ):
      return "active"
    return "deletable"
  except SymlinkRejectedError:
    return "symlink_rejected"
  except OSError:
    return "uninspectable"
  finally:
    os.close(seg_fd)


def segment_dir_is_active(
  segment_dir_path: str,
  *,
  is_current_route: bool = False,
  now: float | None = None,
) -> bool:
  return (
    inspect_segment_delete_status(
      segment_dir_path,
      is_current_route=is_current_route,
      now=now,
    )
    == "active"
  )


def storage_info() -> dict[str, int] | None:
  target = DASHCAM_ROOT if os.path.exists(DASHCAM_ROOT) else os.path.dirname(DASHCAM_ROOT)
  if not target:
    return None
  try:
    st = os.statvfs(target)
  except OSError:
    return None
  unit = st.f_frsize if st.f_frsize > 0 else st.f_bsize
  total = int(st.f_blocks) * int(unit)
  available = int(st.f_bavail) * int(unit)
  used = max(0, total - available)
  return {
    "totalBytes": total,
    "availableBytes": available,
    "usedBytes": used,
  }
