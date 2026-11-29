"""Road Viewer RV1-Diag client (crash, event, snapshot, heartbeat).

Reuses the existing pairing file (/data/carrot/state/road_viewer_secret.json)
and RV1 HMAC-SHA256 signing specification without adding any new Params.
Silently skips when no valid Road Viewer pairing file is present.
"""
from __future__ import annotations

from dataclasses import dataclass
import hashlib
import hmac
import ipaddress
import json
import math
import re
import secrets
import time
import urllib.error
import urllib.request
import uuid
from typing import Any, Callable

from . import config as rv_config

CRASH_PATH = "/api/device/diagnostics/crash"
EVENT_PATH = "/api/device/diagnostics/event"
SNAPSHOT_PATH = "/api/device/diagnostics/snapshot"
HEARTBEAT_PATH = "/api/device/heartbeat"

MAX_CRASH_TMUX_BYTES = 256 * 1024          # 262,144
MAX_CRASH_BODY_BYTES = 512 * 1024          # 524,288
MAX_EVENT_MESSAGE_BYTES = 4 * 1024         # 4,096
MAX_EVENT_TMUX_BYTES = 512 * 1024          # 524,288
MAX_EVENT_BODY_BYTES = 1024 * 1024         # 1,048,576
MAX_SNAPSHOT_TOGGLES_BYTES = 1024 * 1024   # 1,048,576
MAX_SNAPSHOT_TMUX_BYTES = 512 * 1024       # 524,288
MAX_SNAPSHOT_BODY_BYTES = 2 * 1024 * 1024  # 2,097,152
MAX_HEARTBEAT_BODY_BYTES = 4 * 1024        # 4,096

VALID_EVENT_KINDS = frozenset((
  "exception",
  "log",
  "can_error",
  "spi_error",
  "egpu_error",
  "tmux_send",
))
VALID_SNAPSHOT_TRIGGERS = frozenset(("onroad_60s", "boot", "manual"))

_CLIENT_ID_RE = re.compile(r"^[A-Za-z0-9_.-]{1,64}$")
_STRICT_IPV4_RE = re.compile(r"^(?:0|[1-9][0-9]{0,2})(?:\.(?:0|[1-9][0-9]{0,2})){3}$")
_RFC1918_NETWORKS = (
  ipaddress.IPv4Network("10.0.0.0/8"),
  ipaddress.IPv4Network("172.16.0.0/12"),
  ipaddress.IPv4Network("192.168.0.0/16"),
)

NON_RETRYABLE_STATUSES = frozenset((400, 401, 403, 404, 413))
DEFAULT_DIAG_RETRY_DELAYS = (1.0, 2.0)
DEFAULT_TIMEOUT_S = 15.0
HEARTBEAT_TIMEOUT_S = 5.0
# Explicit User-Agent avoids Cloudflare Browser Integrity Check (HTTP 403 / error 1010)
# that rejects Python urllib's default "Python-urllib/3.x" header on external routes.
DEFAULT_USER_AGENT = "CarrotPilot-RoadViewer/1.0"


@dataclass
class DiagResult:
  ok: bool
  status: int = 0
  skipped: bool = False
  retryable: bool = False
  error: str = ""
  body: dict[str, Any] | None = None
  attempts: int = 0


def is_rfc1918_ipv4(value: Any) -> bool:
  """Return True only for canonical RFC1918 private IPv4 addresses (10/8, 172.16/12, 192.168/16)."""
  if not isinstance(value, str) or not _STRICT_IPV4_RE.fullmatch(value):
    return False
  try:
    addr = ipaddress.IPv4Address(value)
  except ValueError:
    return False
  return any(addr in net for net in _RFC1918_NETWORKS)


def load_credentials() -> tuple[dict[str, str] | None, str]:
  """Load Road Viewer pairing credentials without raising."""
  try:
    creds = rv_config.load()
  except ValueError as exc:
    return None, str(exc) or "credentials_corrupt"
  except Exception:
    return None, "credentials_corrupt"
  if creds is None:
    return None, "disconnected"
  return creds, ""


def signed_headers(
  credentials: dict[str, str],
  method: str,
  path: str,
  body: bytes,
  *,
  now: float | None = None,
  nonce: str | None = None,
) -> dict[str, str]:
  """Compute RV1 HMAC-SHA256 headers matching Road Viewer src/auth.rs:188-254."""
  if not isinstance(path, str) or not path.startswith("/") or "?" in path or "#" in path:
    raise ValueError("unexpected_query")
  if not isinstance(body, (bytes, bytearray)):
    raise TypeError("body must be bytes")
  stamp = str(int(time.time() if now is None else now))
  req_nonce = secrets.token_urlsafe(24) if nonce is None else nonce
  body_hash = hashlib.sha256(body).hexdigest()
  canonical = "\n".join((
    "RV1",
    credentials["device_id"],
    stamp,
    req_nonce,
    method.upper(),
    path,
    body_hash,
  ))
  # IMPORTANT: device_secret is used as 64-byte ASCII, never hex-decoded.
  signature = hmac.new(
    credentials["device_secret"].encode("ascii"),
    canonical.encode("utf-8"),
    hashlib.sha256,
  ).hexdigest()
  return {
    "Content-Type": "application/json",
    "X-RV-Device": credentials["device_id"],
    "X-RV-Timestamp": stamp,
    "X-RV-Nonce": req_nonce,
    "X-RV-Signature": signature,
  }


def _truncate_utf8_tail(text: Any, max_bytes: int) -> str:
  raw = str(text if text is not None else "").encode("utf-8", errors="replace")
  if len(raw) <= max_bytes:
    return raw.decode("utf-8")
  sliced = raw[-max_bytes:]
  return sliced.decode("utf-8", errors="ignore")


def _truncate_utf8_head(text: Any, max_bytes: int) -> str:
  raw = str(text if text is not None else "").encode("utf-8", errors="replace")
  if len(raw) <= max_bytes:
    return raw.decode("utf-8")
  sliced = raw[:max_bytes]
  return sliced.decode("utf-8", errors="ignore")


def _clean_str(value: Any, max_chars: int) -> str | None:
  if value is None:
    return None
  if isinstance(value, bytes):
    value = value.decode("utf-8", errors="replace")
  text = str(value).strip()
  if not text:
    return None
  return text[:max_chars]


def _valid_client_id(value: Any) -> str:
  if isinstance(value, str) and _CLIENT_ID_RE.fullmatch(value):
    return value
  return uuid.uuid4().hex


def _valid_ts(value: Any) -> float:
  try:
    ts = float(value)
    if math.isfinite(ts) and ts > 0:
      return ts
  except (TypeError, ValueError):
    pass
  return float(time.time())


def _bounded_toggle_values(toggle_values: dict[str, Any], max_bytes: int = MAX_SNAPSHOT_TOGGLES_BYTES) -> dict[str, Any]:
  if not isinstance(toggle_values, dict):
    return {}
  encoded = json.dumps(toggle_values, ensure_ascii=False, separators=(",", ":")).encode("utf-8")
  if len(encoded) <= max_bytes:
    return toggle_values
  # Deterministically keep entries within budget, dropping largest values first.
  items = []
  for key, val in toggle_values.items():
    k = str(key)
    try:
      size = len(json.dumps({k: val}, ensure_ascii=False, separators=(",", ":")).encode("utf-8"))
    except Exception:
      val = str(val)
      size = len(json.dumps({k: val}, ensure_ascii=False, separators=(",", ":")).encode("utf-8"))
    items.append((size, k, val))
  items.sort(key=lambda item: (item[0], item[1]))
  bounded: dict[str, Any] = {}
  used = 2  # "{}"
  for size, k, val in items:
    if used + size > max_bytes:
      continue
    bounded[k] = val
    used += size
  return bounded


def _parse_json_dict(raw: bytes) -> dict[str, Any] | None:
  try:
    parsed = json.loads(raw.decode("utf-8", errors="replace"))
    return parsed if isinstance(parsed, dict) else None
  except Exception:
    return None


def post_signed_json(
  path: str,
  payload: dict[str, Any],
  *,
  max_body_bytes: int,
  timeout_s: float = DEFAULT_TIMEOUT_S,
  retry_delays: tuple[float, ...] = DEFAULT_DIAG_RETRY_DELAYS,
  credentials: dict[str, str] | None = None,
  opener: Callable[..., Any] | None = None,
  sleep_fn: Callable[[float], None] = time.sleep,
  now_fn: Callable[[], float] | None = None,
) -> DiagResult:
  """POST a signed RV1 JSON payload, re-signing with fresh timestamp/nonce on each retry."""
  if "?" in path or "#" in path or not path.startswith("/"):
    return DiagResult(ok=False, retryable=False, error="unexpected_query")

  if credentials is None:
    credentials, err = load_credentials()
    if credentials is None:
      return DiagResult(ok=False, skipped=True, retryable=False, error=err)

  base_url = credentials["url"].rstrip("/")
  if "?" in base_url or "#" in base_url:
    return DiagResult(ok=False, retryable=False, error="invalid_url")

  body = json.dumps(payload, ensure_ascii=False, separators=(",", ":")).encode("utf-8")
  if len(body) > max_body_bytes:
    return DiagResult(ok=False, status=413, retryable=False, error="request_too_large")

  http_open = opener or urllib.request.urlopen
  full_url = base_url + path
  total_attempts = 1 + len(retry_delays)
  last_result = DiagResult(ok=False, retryable=True, error="unreachable")

  for attempt in range(1, total_attempts + 1):
    headers = {
      **signed_headers(
        credentials,
        "POST",
        path,
        body,
        now=now_fn() if now_fn is not None else None,
      ),
      "User-Agent": DEFAULT_USER_AGENT,
    }
    req = urllib.request.Request(
      url=full_url,
      data=body,
      headers=headers,
      method="POST",
    )
    try:
      with http_open(req, timeout=timeout_s) as resp:
        status = int(getattr(resp, "status", None) or getattr(resp, "code", 200))
        raw = resp.read()
        parsed = _parse_json_dict(raw)
        if 200 <= status < 300:
          return DiagResult(ok=True, status=status, body=parsed, attempts=attempt)
        err_code = str((parsed or {}).get("error") or f"http_{status}")
        retryable = status == 429 or status >= 500
        last_result = DiagResult(ok=False, status=status, retryable=retryable, error=err_code, body=parsed, attempts=attempt)
        if status in NON_RETRYABLE_STATUSES or not retryable:
          return last_result
    except urllib.error.HTTPError as exc:
      status = int(exc.code)
      try:
        raw = exc.read()
      except Exception:
        raw = b""
      parsed = _parse_json_dict(raw)
      err_code = str((parsed or {}).get("error") or f"http_{status}")
      retryable = status == 429 or status >= 500
      last_result = DiagResult(ok=False, status=status, retryable=retryable, error=err_code, body=parsed, attempts=attempt)
      if status in NON_RETRYABLE_STATUSES or not retryable:
        return last_result
    except (urllib.error.URLError, OSError, TimeoutError) as exc:
      last_result = DiagResult(ok=False, status=0, retryable=True, error=str(exc) or "unreachable", attempts=attempt)
    except Exception as exc:
      return DiagResult(ok=False, status=0, retryable=False, error=str(exc) or "upload_failed", attempts=attempt)

    if attempt <= len(retry_delays):
      sleep_fn(retry_delays[attempt - 1])

  return last_result


def build_crash_payload(
  *,
  process_name: str,
  exit_code: int,
  tmux: str,
  ts: float | None = None,
  event_id: str | None = None,
  pid: int | None = None,
  signal_name: str | None = None,
  branch: str | None = None,
  commit: str | None = None,
  car_name: str | None = None,
) -> dict[str, Any]:
  name = _clean_str(process_name, 128)
  if not name:
    raise ValueError("invalid process_name")
  payload: dict[str, Any] = {
    "event_id": _valid_client_id(event_id),
    "process_name": name,
    "exit_code": int(exit_code),
    "tmux": _truncate_utf8_tail(tmux, MAX_CRASH_TMUX_BYTES),
    "ts": _valid_ts(ts),
  }
  if pid is not None and int(pid) >= 0:
    payload["pid"] = int(pid)
  sig = _clean_str(signal_name, 32)
  if sig:
    payload["signal"] = sig
  br = _clean_str(branch, 128)
  if br:
    payload["branch"] = br
  cm = _clean_str(commit, 64)
  if cm:
    payload["commit"] = cm
  car = _clean_str(car_name, 128)
  if car:
    payload["car_name"] = car
  return payload


def send_crash(
  *,
  process_name: str,
  exit_code: int,
  tmux: str,
  ts: float | None = None,
  event_id: str | None = None,
  pid: int | None = None,
  signal_name: str | None = None,
  branch: str | None = None,
  commit: str | None = None,
  car_name: str | None = None,
  timeout_s: float = DEFAULT_TIMEOUT_S,
  retry_delays: tuple[float, ...] = DEFAULT_DIAG_RETRY_DELAYS,
  credentials: dict[str, str] | None = None,
  opener: Callable[..., Any] | None = None,
  sleep_fn: Callable[[float], None] = time.sleep,
  now_fn: Callable[[], float] | None = None,
) -> DiagResult:
  payload = build_crash_payload(
    process_name=process_name,
    exit_code=exit_code,
    tmux=tmux,
    ts=ts,
    event_id=event_id,
    pid=pid,
    signal_name=signal_name,
    branch=branch,
    commit=commit,
    car_name=car_name,
  )
  return post_signed_json(
    CRASH_PATH,
    payload,
    max_body_bytes=MAX_CRASH_BODY_BYTES,
    timeout_s=timeout_s,
    retry_delays=retry_delays,
    credentials=credentials,
    opener=opener,
    sleep_fn=sleep_fn,
    now_fn=now_fn,
  )


def build_event_payload(
  *,
  kind: str,
  tmux_log: str,
  ts: float | None = None,
  event_id: str | None = None,
  message: str | None = None,
  branch: str | None = None,
  commit: str | None = None,
  car_name: str | None = None,
) -> dict[str, Any]:
  if kind not in VALID_EVENT_KINDS:
    raise ValueError(f"invalid event kind: {kind}")
  payload: dict[str, Any] = {
    "event_id": _valid_client_id(event_id),
    "kind": kind,
    "tmux_log": _truncate_utf8_tail(tmux_log, MAX_EVENT_TMUX_BYTES),
    "ts": _valid_ts(ts),
  }
  if message:
    msg = _truncate_utf8_head(str(message).strip(), MAX_EVENT_MESSAGE_BYTES)
    if msg:
      payload["message"] = msg
  br = _clean_str(branch, 128)
  if br:
    payload["branch"] = br
  cm = _clean_str(commit, 64)
  if cm:
    payload["commit"] = cm
  car = _clean_str(car_name, 128)
  if car:
    payload["car_name"] = car
  return payload


def send_event(
  *,
  kind: str,
  tmux_log: str,
  ts: float | None = None,
  event_id: str | None = None,
  message: str | None = None,
  branch: str | None = None,
  commit: str | None = None,
  car_name: str | None = None,
  timeout_s: float = DEFAULT_TIMEOUT_S,
  retry_delays: tuple[float, ...] = DEFAULT_DIAG_RETRY_DELAYS,
  credentials: dict[str, str] | None = None,
  opener: Callable[..., Any] | None = None,
  sleep_fn: Callable[[float], None] = time.sleep,
  now_fn: Callable[[], float] | None = None,
) -> DiagResult:
  payload = build_event_payload(
    kind=kind,
    tmux_log=tmux_log,
    ts=ts,
    event_id=event_id,
    message=message,
    branch=branch,
    commit=commit,
    car_name=car_name,
  )
  return post_signed_json(
    EVENT_PATH,
    payload,
    max_body_bytes=MAX_EVENT_BODY_BYTES,
    timeout_s=timeout_s,
    retry_delays=retry_delays,
    credentials=credentials,
    opener=opener,
    sleep_fn=sleep_fn,
    now_fn=now_fn,
  )


def build_snapshot_payload(
  *,
  toggle_values: dict[str, Any],
  ts: float | None = None,
  snapshot_id: str | None = None,
  trigger: str = "onroad_60s",
  tmux_log: str | None = None,
  branch: str | None = None,
  commit: str | None = None,
  car_name: str | None = None,
) -> dict[str, Any]:
  if trigger not in VALID_SNAPSHOT_TRIGGERS:
    raise ValueError(f"invalid snapshot trigger: {trigger}")
  payload: dict[str, Any] = {
    "snapshot_id": _valid_client_id(snapshot_id),
    "trigger": trigger,
    "toggle_values": _bounded_toggle_values(toggle_values, MAX_SNAPSHOT_TOGGLES_BYTES),
    "ts": _valid_ts(ts),
  }
  if tmux_log is not None:
    payload["tmux_log"] = _truncate_utf8_tail(tmux_log, MAX_SNAPSHOT_TMUX_BYTES)
  br = _clean_str(branch, 128)
  if br:
    payload["branch"] = br
  cm = _clean_str(commit, 64)
  if cm:
    payload["commit"] = cm
  car = _clean_str(car_name, 128)
  if car:
    payload["car_name"] = car
  return payload


def send_snapshot(
  *,
  toggle_values: dict[str, Any],
  ts: float | None = None,
  snapshot_id: str | None = None,
  trigger: str = "onroad_60s",
  tmux_log: str | None = None,
  branch: str | None = None,
  commit: str | None = None,
  car_name: str | None = None,
  timeout_s: float = DEFAULT_TIMEOUT_S,
  retry_delays: tuple[float, ...] = DEFAULT_DIAG_RETRY_DELAYS,
  credentials: dict[str, str] | None = None,
  opener: Callable[..., Any] | None = None,
  sleep_fn: Callable[[float], None] = time.sleep,
  now_fn: Callable[[], float] | None = None,
) -> DiagResult:
  payload = build_snapshot_payload(
    toggle_values=toggle_values,
    ts=ts,
    snapshot_id=snapshot_id,
    trigger=trigger,
    tmux_log=tmux_log,
    branch=branch,
    commit=commit,
    car_name=car_name,
  )
  return post_signed_json(
    SNAPSHOT_PATH,
    payload,
    max_body_bytes=MAX_SNAPSHOT_BODY_BYTES,
    timeout_s=timeout_s,
    retry_delays=retry_delays,
    credentials=credentials,
    opener=opener,
    sleep_fn=sleep_fn,
    now_fn=now_fn,
  )


def build_heartbeat_payload(
  *,
  local_ip: str,
  is_onroad: bool,
  ts: float | None = None,
  port: int = 7000,
  branch: str | None = None,
  commit: str | None = None,
  car_name: str | None = None,
) -> dict[str, Any]:
  if not is_rfc1918_ipv4(local_ip):
    raise ValueError("invalid_local_ip")
  port_int = int(port)
  if not 1 <= port_int <= 65535:
    raise ValueError("invalid_port")
  payload: dict[str, Any] = {
    "local_ip": local_ip,
    "port": port_int,
    "is_onroad": bool(is_onroad),
    "ts": _valid_ts(ts),
  }
  br = _clean_str(branch, 128)
  if br:
    payload["branch"] = br
  cm = _clean_str(commit, 64)
  if cm:
    payload["commit"] = cm
  car = _clean_str(car_name, 128)
  if car:
    payload["car_name"] = car
  return payload


def send_heartbeat(
  *,
  local_ip: str,
  is_onroad: bool,
  ts: float | None = None,
  port: int = 7000,
  branch: str | None = None,
  commit: str | None = None,
  car_name: str | None = None,
  timeout_s: float = HEARTBEAT_TIMEOUT_S,
  retry_delays: tuple[float, ...] = (),
  credentials: dict[str, str] | None = None,
  opener: Callable[..., Any] | None = None,
  sleep_fn: Callable[[float], None] = time.sleep,
  now_fn: Callable[[], float] | None = None,
) -> DiagResult:
  if not is_rfc1918_ipv4(local_ip):
    return DiagResult(ok=False, skipped=True, retryable=False, error="invalid_local_ip")
  payload = build_heartbeat_payload(
    local_ip=local_ip,
    is_onroad=is_onroad,
    ts=ts,
    port=port,
    branch=branch,
    commit=commit,
    car_name=car_name,
  )
  return post_signed_json(
    HEARTBEAT_PATH,
    payload,
    max_body_bytes=MAX_HEARTBEAT_BODY_BYTES,
    timeout_s=timeout_s,
    retry_delays=retry_delays,
    credentials=credentials,
    opener=opener,
    sleep_fn=sleep_fn,
    now_fn=now_fn,
  )
