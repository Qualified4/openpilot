from __future__ import annotations

import base64
import os
import socket
import subprocess
import time
from typing import Any

from aiohttp import ClientSession, ClientTimeout

from .params import get_param_values

try:
  from openpilot.system.hardware import HARDWARE
except Exception:
  HARDWARE = None

_OBFUSCATION_KEY = b""
_OBFUSCATED_WEBHOOK_URL = ""


def _decode_obfuscated_webhook_url() -> str:
  return ""


def support_discord_webhook_url() -> str:
  # Disabled: Discord webhook notifications are blocked.
  return ""


def _repo_dir() -> str:
  return os.environ.get("CARROT_REPO_DIR", "/data/openpilot")


def _git_text(args: list[str], default: str = "unknown") -> str:
  try:
    result = subprocess.run(
      ["git", *args],
      cwd=_repo_dir(),
      capture_output=True,
      text=True,
      timeout=4,
    )
    if result.returncode == 0:
      return (result.stdout or "").strip() or default
  except Exception:
    pass
  return default


def _device_serial(params: dict[str, Any]) -> str:
  for key in ("HardwareSerial", "DeviceSerial", "Serial", "CarrotSerial"):
    value = str(params.get(key) or "").strip()
    if value:
      return value
  for key in ("CARROT_DEVICE_SERIAL", "DEVICE_SERIAL", "SERIAL"):
    value = os.environ.get(key, "").strip()
    if value:
      return value
  try:
    getter = getattr(HARDWARE, "get_serial", None) if HARDWARE is not None else None
    if callable(getter):
      value = str(getter() or "").strip()
      if value:
        return value
  except Exception:
    pass
  return "unknown"


def support_metadata() -> dict[str, str]:
  params = get_param_values(
    ["CarName", "DongleId", "HardwareSerial", "DeviceSerial", "Serial", "CarrotSerial"],
    {
      "CarName": "none",
      "DongleId": "unknown",
      "HardwareSerial": "",
      "DeviceSerial": "",
      "Serial": "",
      "CarrotSerial": "",
    },
  )
  return {
    "carName": str(params.get("CarName") or "none").strip() or "none",
    "dongleId": str(params.get("DongleId") or "unknown").strip() or "unknown",
    "serial": _device_serial(params),
    "branch": _git_text(["branch", "--show-current"]),
    "commit": _git_text(["rev-parse", "--short", "HEAD"]),
    "commitDate": _git_text(["show", "-s", "--date=format:%Y-%m-%d %H:%M:%S", "--format=%cd", "HEAD"]),
    "host": socket.gethostname(),
  }


def _support_message(payload: dict[str, Any]) -> str:
  meta = payload.get("meta") or {}
  note = str(payload.get("note") or "").strip()
  commit = str(meta.get("commit") or "").strip()
  commit_date = meta.get("commitDate") or "unknown"
  commit_text = (
    f"[{commit}](https://github.com/ajouatom/openpilot/commit/{commit})"
    if commit and commit != "unknown"
    else "unknown"
  )
  permission_mode = str(payload.get("permissionMode") or "approve_each")
  permission_text = {
    "approve_each": "항상 확인",
    "allow_all": "전체 허용",
  }.get(permission_mode, permission_mode)
  expires_text = payload.get("ttl_minutes") or 30
  if expires_text == "unlimited":
    expires_text = "unlimited"
  else:
    expires_text = f"{expires_text} min"
  lines = [
    "# Carrot Remote Terminal",
    "### Session",
    f"- Time: {payload.get('createdAt') or time.strftime('%Y-%m-%d %H:%M:%S')}",
    f"- Session ID: {payload.get('sessionId') or 'unknown'}",
    "### Access",
    f"- Link: {payload.get('url') or ''}",
    f"- PIN: **__{payload.get('pin') or ''}__**",
    f"- Expires: {expires_text}",
    f"- Permission: {permission_text}",
  ]
  if permission_mode == "approve_each":
    lines.append(f"- Approval timeout: {payload.get('commandTimeoutSeconds') or 30} sec")
  if note:
    lines.extend([
      "### Issue",
      f"- Note: {note[:500]}",
    ])
  lines.extend([
    "### Device",
    f"- Car name: {meta.get('carName') or 'none'}",
    f"- DongleId: {meta.get('dongleId') or 'unknown'}",
    f"- Serial: {meta.get('serial') or 'unknown'}",
    f"- Branch: {meta.get('branch') or 'unknown'}",
    f"- Commit: {commit_text} ({commit_date})",
  ])
  return "\n".join(lines)[:1900]


async def send_support_webhook(session: ClientSession | None, payload: dict[str, Any]) -> dict[str, Any]:
  # Disabled: Discord webhook notifications are blocked.
  return {"configured": False, "ok": False, "skipped": True, "disabled": True}
