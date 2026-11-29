from __future__ import annotations

import asyncio
import hashlib
import json
import os
import socket
import time
from typing import Any
from urllib.parse import urlparse, urlunparse

from aiohttp import ClientSession

from .params import HAS_PARAMS, Params, get_param_values, infer_type_from_setting
from .settings import get_settings_cached


DEFAULT_TIMEOUT_S = 4.0
DEFAULT_RETRY_COUNT = 5
DEFAULT_RETRY_DELAY_S = 15.0
USER_AGENT = "openpilot-carrot-param-value/1"
_popular_values_memory: dict[str, Any] | None = None


def _decode_default_base_url() -> str:
  # Disabled: external cpv.jominki354.live telemetry is blocked.
  return ""


def _env_float(name: str, default: float) -> float:
  try:
    return float(str(os.environ.get(name, "")).strip() or default)
  except Exception:
    return default


def _env_int(name: str, default: int) -> int:
  try:
    return int(str(os.environ.get(name, "")).strip() or default)
  except Exception:
    return default


def _param_text(params: Params, key: str, default: str = "") -> str:
  try:
    value = params.get(key)
    if isinstance(value, bytes):
      value = value.decode("utf-8", errors="replace")
    text = str(value or "").strip()
    return text or default
  except Exception:
    return default


def _meaningful_device_id(value: str) -> str:
  text = str(value or "").strip()
  if not text:
    return ""
  if text.lower() in {"unknown", "none", "null", "unregistereddevice"}:
    return ""
  return text


def _device_id(params: Params) -> str:
  for value in (
    _param_text(params, "DongleId"),
    _param_text(params, "HardwareSerial"),
  ):
    value = _meaningful_device_id(value)
    if value:
      return value
  return socket.gethostname() or "comma"


def _repo_id_from_remote(remote: str) -> str:
  text = str(remote or "").strip()
  if not text:
    return ""
  if text.startswith("git@github.com:"):
    text = "https://github.com/" + text.split(":", 1)[1]
  parsed = urlparse(text)
  path = parsed.path.strip("/")
  if path.endswith(".git"):
    path = path[:-4]
  parts = [part for part in path.split("/") if part]
  if len(parts) >= 2:
    return f"{parts[-2]}/{parts[-1]}"
  return ""


def _snapshot_url(params: Params | None = None) -> str:
  # Disabled: external cpv.jominki354.live snapshot upload is blocked.
  return ""


def _popular_url(params: Params | None = None) -> str:
  # Disabled: external cpv.jominki354.live popular query is blocked.
  return ""


def _settings_hash(data: dict[str, Any], param_names: list[str]) -> str:
  params = data.get("params", [])
  by_name = {str(item.get("name") or ""): item for item in params if isinstance(item, dict)}
  catalog = []
  for name in param_names:
    item = by_name.get(name, {})
    catalog.append({
      "name": name,
      "min": item.get("min"),
      "max": item.get("max"),
      "default": item.get("default"),
      "unit": item.get("unit"),
    })
  payload = {
    "apilot": data.get("apilot"),
    "params": catalog,
  }
  raw = json.dumps(payload, ensure_ascii=False, sort_keys=True, separators=(",", ":"))
  return hashlib.sha256(raw.encode("utf-8")).hexdigest()


def _param_catalog_payload(by_name: dict[str, dict[str, Any]], param_names: list[str]) -> dict[str, dict[str, Any]]:
  catalog: dict[str, dict[str, Any]] = {}
  for name in param_names:
    item = by_name.get(name, {})
    catalog[name] = {
      "min": item.get("min"),
      "max": item.get("max"),
      "default": item.get("default"),
      "unit": item.get("unit"),
    }
  return catalog


def _coerce_value(value: Any, setting: dict[str, Any]) -> Any:
  kind = infer_type_from_setting(setting)
  if kind == "bool":
    if isinstance(value, str):
      return 1 if value.strip().lower() in {"1", "true", "on", "yes"} else 0
    return 1 if bool(value) else 0
  if kind == "int":
    try:
      return int(float(value))
    except Exception:
      return int(setting.get("default") or 0)
  if kind == "float":
    try:
      return float(value)
    except Exception:
      return float(setting.get("default") or 0.0)
  return value


def build_snapshot_payload() -> dict[str, Any] | None:
  if not HAS_PARAMS:
    return None

  data, _, by_name, _ = get_settings_cached()
  param_names = [name for name in by_name.keys() if name]
  if not param_names:
    return None

  params = Params()
  car_key = _param_text(params, "CarSelected3")
  if not car_key:
    return None
  device_id = _device_id(params)
  if not device_id:
    return None

  defaults = {name: by_name.get(name, {}).get("default", 0) for name in param_names}
  raw_values = get_param_values(param_names, defaults)
  values = {
    name: _coerce_value(raw_values.get(name, defaults.get(name, 0)), by_name.get(name, {}))
    for name in param_names
  }

  repo_remote = _param_text(params, "GitRemote")
  settings_version = data.get("apilot")
  try:
    settings_version = int(settings_version)
  except Exception:
    settings_version = None

  return {
    "schema_version": 1,
    "device_id": device_id,
    "repo_id": _repo_id_from_remote(repo_remote),
    "repo_remote": repo_remote,
    "car_key_type": "CarSelected3",
    "car_key": car_key,
    "settings_version": settings_version,
    "settings_hash": _settings_hash(data, param_names),
    "app_commit": _param_text(params, "GitCommit"),
    "param_catalog": _param_catalog_payload(by_name, param_names),
    "values": values,
  }


def _current_settings_hash() -> str:
  if not HAS_PARAMS:
    return ""
  try:
    data, _, by_name, _ = get_settings_cached()
    param_names = [name for name in by_name.keys() if name]
    return _settings_hash(data, param_names) if param_names else ""
  except Exception:
    return ""


def _current_car_key() -> str:
  if not HAS_PARAMS:
    return ""
  return _param_text(Params(), "CarSelected3")


def _empty_cache(car_key: str = "", settings_hash: str = "") -> dict[str, Any]:
  return {
    "ok": True,
    "source": "empty",
    "updated_at": 0,
    "fetched_at": 0,
    "car_key_type": "CarSelected3",
    "car_key": car_key,
    "settings_hash": settings_hash,
    "popular_values": {},
  }


def read_popular_values_memory() -> dict[str, Any]:
  data = _popular_values_memory
  if not isinstance(data, dict):
    return _empty_cache(_current_car_key(), _current_settings_hash())
  current_car_key = _current_car_key()
  current_settings_hash = _current_settings_hash()
  cached_car_key = str(data.get("car_key") or "")
  cached_settings_hash = str(data.get("settings_hash") or "")
  if current_car_key and cached_car_key and current_car_key != cached_car_key:
    return _empty_cache(current_car_key, current_settings_hash)
  if current_settings_hash and cached_settings_hash and current_settings_hash != cached_settings_hash:
    return _empty_cache(current_car_key, current_settings_hash)
  result = dict(data)
  result.setdefault("ok", True)
  result.setdefault("source", "memory")
  result.setdefault("settings_hash", current_settings_hash)
  result.setdefault("popular_values", {})
  return result


def store_popular_values_memory(data: dict[str, Any]) -> dict[str, Any]:
  global _popular_values_memory
  clean = {
    "ok": bool(data.get("ok", True)),
    "source": "remote",
    "fetched_at": int(time.time()),
    "car_key_type": str(data.get("car_key_type") or "CarSelected3"),
    "car_key": str(data.get("car_key") or ""),
    "settings_hash": str(data.get("settings_hash") or _current_settings_hash()),
    "popular_values": data.get("popular_values") if isinstance(data.get("popular_values"), dict) else {},
  }
  _popular_values_memory = clean
  return clean


def get_popular_value_detail(name: str) -> dict[str, Any]:
  cache = read_popular_values_memory()
  values = cache.get("popular_values")
  if not isinstance(values, dict):
    values = {}
  detail = values.get(str(name or ""))
  if not isinstance(detail, dict):
    return {"top_values": []}
  return detail


def _cf_access_token(params: Params | None = None) -> tuple[str, str]:
  return "", ""


def _request_headers(params: Params | None = None) -> dict[str, str]:
  return {"User-Agent": USER_AGENT}


async def _post_snapshot(session: ClientSession, url: str, payload: dict[str, Any], timeout_s: float, headers: dict[str, str]) -> tuple[bool, int, str]:
  return False, 0, "disabled"


async def download_popular_values_once(session: ClientSession) -> dict[str, Any] | None:
  # Disabled: external cpv.jominki354.live query is blocked.
  return None


async def popular_value_upload_once(session: ClientSession) -> bool:
  # Disabled: external cpv.jominki354.live boot snapshot upload is blocked.
  return False


async def refresh_popular_values_once(session: ClientSession, *, upload: bool = True) -> dict[str, Any]:
  cache = read_popular_values_memory()
  cache["uploaded"] = False
  return cache


def start_popular_value_upload(app: Any) -> asyncio.Task | None:
  # Disabled: do not upload settings snapshots to external cpv server.
  return None


_popular_refresh_last_at = 0.0
_popular_refresh_task: asyncio.Task | None = None


def schedule_popular_value_refresh(app: Any, min_interval: float | None = None) -> None:
  # Disabled: do not fetch popular values from external cpv server.
  return
