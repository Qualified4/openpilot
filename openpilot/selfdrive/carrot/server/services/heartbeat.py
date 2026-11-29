import socket
import time

from aiohttp import web

from .params import Params


def get_local_ip() -> str:
  try:
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
      s.connect(("8.8.8.8", 80))
      return s.getsockname()[0]
  except Exception:
    # fallback: hostname 방식(가끔 127.0.1.1 나올 수 있음)
    try:
      return socket.gethostbyname(socket.gethostname())
    except Exception:
      return "0.0.0.0"


def register_my_ip_sync(params: "Params | None" = None) -> tuple[bool, str]:
  """Disabled: external shind0.synology.me heartbeat is blocked; Road Viewer heartbeat is used instead."""
  return False, "disabled"


async def heartbeat_loop(app: web.Application):
  """Disabled: external shind0.synology.me heartbeat loop is no longer started."""
  app["hb_last"] = {
    "ok": False,
    "msg": "disabled",
    "ts": time.time(),
    "disabled": True,
  }
  return
