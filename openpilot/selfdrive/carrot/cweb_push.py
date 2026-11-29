#!/usr/bin/env python3
"""Road Viewer Netlink IPv4-change & state Heartbeat daemon.

Replaces the legacy cwp.jominki354.live push daemon while keeping the `cweb_push`
managed process entry intact for onroad-gate compatibility.

- Listens on Linux Netlink (AF_NETLINK, NETLINK_ROUTE, RTMGRP_IPV4_IFADDR) for
  millisecond-latency IPv4 address changes.
- Sends POST /api/device/heartbeat (RV1 HMAC-SHA256) immediately when the local
  IPv4 is RFC1918 private (10/8, 172.16/12, 192.168/16), with fast retries
  (0.5s -> 1.0s -> 2.0s) to ride out post-DHCP routing initialization.
- Sends auxiliary heartbeats every 45s (matching server online_ttl_s=90s) or
  immediately whenever is_onroad or branch changes.
- Falls back cleanly to a 5s poll when AF_NETLINK is unavailable.
- Silently skips all network I/O when Road Viewer is not paired.
"""
from __future__ import annotations

import argparse
import json
import os
import select
import socket
import struct
import time
from typing import Any, Callable

try:
  from openpilot.common.params import Params
except Exception:
  Params = None  # type: ignore[assignment,misc]

from openpilot.selfdrive.carrot.server.road_viewer import diagnostics

DEFAULT_WEB_PORT = 7000
DEFAULT_IFACE = "wlan0"
DEFAULT_HEARTBEAT_INTERVAL_S = 45.0
DEFAULT_FALLBACK_POLL_S = 5.0
DEFAULT_STATE_CHECK_S = 5.0
DEFAULT_TIMEOUT_S = 5.0
IP_CHANGE_RETRY_DELAYS = (0.5, 1.0, 2.0)

# Linux rtnetlink constants (uapi/linux/rtnetlink.h)
RTMGRP_IPV4_IFADDR = 0x10
RTM_NEWADDR = 20
RTM_DELADDR = 21
_NLMSG_HDR_FMT = "=IHHII"
_NLMSG_HDR_SIZE = struct.calcsize(_NLMSG_HDR_FMT)


def _param_text(params: Any, key: str, default: str = "") -> str:
  if params is None:
    return default
  try:
    value = params.get(key)
    if isinstance(value, bytes):
      value = value.decode("utf-8", errors="replace")
    value = str(value or "").strip()
    return value or default
  except Exception:
    return default


def _param_bool(params: Any, key: str, default: bool = False) -> bool:
  if params is None:
    return default
  try:
    get_bool = getattr(params, "get_bool", None)
    if callable(get_bool):
      return bool(get_bool(key))
    raw = _param_text(params, key)
    return raw.lower() in {"1", "true", "yes", "on"}
  except Exception:
    return default


def _usable_ip(value: str | None) -> str:
  text = str(value or "").strip()
  return text if diagnostics.is_rfc1918_ipv4(text) else ""


def _iface_ipv4(iface: str) -> str:
  try:
    import fcntl

    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
      raw = fcntl.ioctl(
        sock.fileno(),
        0x8915,  # SIOCGIFADDR
        struct.pack("256s", iface[:15].encode("utf-8")),
      )[20:24]
    return _usable_ip(socket.inet_ntoa(raw))
  except Exception:
    return ""


def _route_ipv4() -> str:
  try:
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
      sock.settimeout(0.5)
      sock.connect(("8.8.8.8", 80))
      return _usable_ip(sock.getsockname()[0])
  except Exception:
    return ""


def get_local_ip(iface: str = DEFAULT_IFACE) -> str:
  """Return the device's RFC1918 private IPv4 address, or empty string."""
  return _iface_ipv4(iface) or _route_ipv4()


def parse_netlink_ipv4_event(data: bytes) -> bool:
  """Return True if raw Netlink packet(s) contain RTM_NEWADDR or RTM_DELADDR."""
  offset = 0
  total = len(data)
  found = False
  while offset + _NLMSG_HDR_SIZE <= total:
    nlmsg_len, nlmsg_type, _flags, _seq, _pid = struct.unpack_from(_NLMSG_HDR_FMT, data, offset)
    if nlmsg_len < _NLMSG_HDR_SIZE:
      break
    if nlmsg_type in (RTM_NEWADDR, RTM_DELADDR):
      found = True
    # Netlink messages are 4-byte aligned (NLMSG_ALIGN).
    aligned = (nlmsg_len + 3) & ~3
    if aligned <= 0:
      break
    offset += aligned
  return found


class NetlinkAddrMonitor:
  """Watches Linux kernel IPv4 address events via AF_NETLINK / NETLINK_ROUTE."""

  def __init__(self, sock: Any | None = None) -> None:
    self.sock = sock
    self._owns_sock = False
    if self.sock is None:
      self.sock = self._open_socket()
      self._owns_sock = self.sock is not None

  @staticmethod
  def _open_socket() -> socket.socket | None:
    af_netlink = getattr(socket, "AF_NETLINK", None)
    netlink_route = getattr(socket, "NETLINK_ROUTE", None)
    if af_netlink is None or netlink_route is None:
      return None
    try:
      sock = socket.socket(af_netlink, socket.SOCK_RAW, netlink_route)
      sock.bind((0, RTMGRP_IPV4_IFADDR))
      sock.setblocking(False)
      return sock
    except OSError:
      return None

  @property
  def available(self) -> bool:
    return self.sock is not None

  def wait(self, timeout_s: float, *, sleep_fn: Callable[[float], None] = time.sleep) -> bool:
    """Block up to timeout_s. Returns True immediately if an IPv4 address event arrived."""
    wait_s = max(0.0, float(timeout_s))
    if self.sock is None:
      sleep_fn(wait_s)
      return False
    try:
      readable, _, _ = select.select([self.sock], [], [], wait_s)
    except OSError:
      sleep_fn(wait_s)
      return False
    if not readable:
      return False

    ipv4_changed = False
    while True:
      try:
        packet = self.sock.recv(65536)
      except BlockingIOError:
        break
      except OSError:
        break
      if not packet:
        break
      if parse_netlink_ipv4_event(packet):
        ipv4_changed = True
    return ipv4_changed

  def close(self) -> None:
    if self._owns_sock and self.sock is not None:
      try:
        self.sock.close()
      except OSError:
        pass
      self.sock = None


class RoadViewerHeartbeatReporter:
  """Sends Road Viewer heartbeats on immediate IP/state changes and every 45s."""

  def __init__(
    self,
    params: Any,
    *,
    iface: str = DEFAULT_IFACE,
    port: int = DEFAULT_WEB_PORT,
    timeout_s: float = DEFAULT_TIMEOUT_S,
    heartbeat_interval_s: float = DEFAULT_HEARTBEAT_INTERVAL_S,
    state_check_interval_s: float = DEFAULT_STATE_CHECK_S,
    fallback_poll_s: float = DEFAULT_FALLBACK_POLL_S,
    dry_run: bool = False,
    ip_getter: Callable[[str], str] = get_local_ip,
    sender: Callable[..., diagnostics.DiagResult] = diagnostics.send_heartbeat,
    monotonic_fn: Callable[[], float] = time.monotonic,
    time_fn: Callable[[], float] = time.time,
    sleep_fn: Callable[[float], None] = time.sleep,
  ) -> None:
    self.params = params
    self.iface = iface
    self.port = int(port)
    self.timeout_s = float(timeout_s)
    self.heartbeat_interval_s = max(float(heartbeat_interval_s), 5.0)
    self.state_check_interval_s = max(float(state_check_interval_s), 0.1)
    self.fallback_poll_s = max(float(fallback_poll_s), 0.1)
    self.dry_run = dry_run
    self.ip_getter = ip_getter
    self.sender = sender
    self.monotonic_fn = monotonic_fn
    self.time_fn = time_fn
    self.sleep_fn = sleep_fn

    self.last_sent_ip = ""
    self.last_sent_onroad: bool | None = None
    self.last_sent_branch: str | None = None
    self.last_sent_at: float | None = None
    self.last_failed_at: float | None = None

  def _status(self, state: str, **extra: Any) -> None:
    data = {
      "state": state,
      "ts": int(self.time_fn()),
      "last_sent_ip": self.last_sent_ip,
      **extra,
    }
    print("[cweb_push] " + json.dumps(data, ensure_ascii=False, separators=(",", ":")), flush=True)

  def _read_state(self) -> tuple[bool, str, str, str]:
    is_onroad = _param_bool(self.params, "IsOnroad", False)
    branch = _param_text(self.params, "GitBranch")
    commit = _param_text(self.params, "GitCommit")
    car_name = _param_text(self.params, "CarName")
    return is_onroad, branch, commit, car_name

  def step(self, *, netlink_event: bool = False) -> bool:
    now = self.monotonic_fn()
    local_ip = self.ip_getter(self.iface)
    if not local_ip or not diagnostics.is_rfc1918_ipv4(local_ip):
      if netlink_event:
        self._status("no_rfc1918_ip")
      return False

    is_onroad, branch, commit, car_name = self._read_state()
    ip_changed = (local_ip != self.last_sent_ip)
    state_changed = (
      self.last_sent_onroad is None
      or is_onroad != self.last_sent_onroad
      or branch != self.last_sent_branch
    )
    periodic_due = (
      self.last_sent_at is None
      or (now - self.last_sent_at) >= self.heartbeat_interval_s
    )

    if not (ip_changed or state_changed or periodic_due):
      return False

    reason = "ip_change" if ip_changed else ("state_change" if state_changed else "periodic")
    retry_delays = IP_CHANGE_RETRY_DELAYS if ip_changed else ()

    if self.dry_run:
      self.last_sent_ip = local_ip
      self.last_sent_onroad = is_onroad
      self.last_sent_branch = branch
      self.last_sent_at = now
      self._status("dry_run", reason=reason, ip=local_ip, is_onroad=is_onroad, branch=branch)
      return True

    result = self.sender(
      local_ip=local_ip,
      is_onroad=is_onroad,
      ts=self.time_fn(),
      port=self.port,
      branch=branch,
      commit=commit,
      car_name=car_name,
      timeout_s=self.timeout_s,
      retry_delays=retry_delays,
      sleep_fn=self.sleep_fn,
    )
    if result.ok:
      self.last_sent_ip = local_ip
      self.last_sent_onroad = is_onroad
      self.last_sent_branch = branch
      self.last_sent_at = self.monotonic_fn()
      self.last_failed_at = None
      self._status("sent", reason=reason, ip=local_ip, is_onroad=is_onroad, http_status=result.status)
      return True

    if result.skipped:
      # Unpaired or invalid IP: update timer so we do not spin tightly.
      self.last_sent_at = self.monotonic_fn()
      self.last_failed_at = None
      return False

    self.last_failed_at = self.monotonic_fn()
    self._status(
      "failed",
      reason=reason,
      ip=local_ip,
      http_status=result.status,
      error=result.error[:240],
      attempts=result.attempts,
    )
    return False

  def next_wait_s(self, *, netlink_available: bool) -> float:
    base = self.state_check_interval_s if netlink_available else self.fallback_poll_s
    now = self.monotonic_fn()
    if self.last_failed_at is not None:
      cooldown = base - (now - self.last_failed_at)
      if cooldown > 0:
        return cooldown
    if self.last_sent_at is None:
      return min(base, 1.0)
    remaining = self.heartbeat_interval_s - (now - self.last_sent_at)
    if remaining <= 0:
      return 0.0
    return min(base, remaining)

  def run_forever(self, monitor: NetlinkAddrMonitor | None = None, *, max_iterations: int | None = None) -> None:
    owns_monitor = monitor is None
    if monitor is None:
      monitor = NetlinkAddrMonitor()
    iterations = 0
    try:
      self.step(netlink_event=False)
      while max_iterations is None or iterations < max_iterations:
        iterations += 1
        wait_s = self.next_wait_s(netlink_available=monitor.available)
        event_arrived = monitor.wait(wait_s, sleep_fn=self.sleep_fn)
        self.step(netlink_event=event_arrived)
    finally:
      if owns_monitor:
        monitor.close()


def main() -> None:
  parser = argparse.ArgumentParser()
  parser.add_argument("--once", action="store_true", help="send one heartbeat check and exit")
  parser.add_argument("--dry-run", action="store_true", help="print heartbeat without POSTing")
  parser.add_argument("--iface", default=os.environ.get("CWEB_PUSH_IFACE", DEFAULT_IFACE))
  parser.add_argument("--port", type=int, default=int(os.environ.get("CWEB_PUSH_PORT", DEFAULT_WEB_PORT)))
  parser.add_argument("--heartbeat-interval", type=float,
                      default=float(os.environ.get("CWEB_PUSH_HEARTBEAT_INTERVAL_S", DEFAULT_HEARTBEAT_INTERVAL_S)))
  parser.add_argument("--timeout", type=float, default=float(os.environ.get("CWEB_PUSH_TIMEOUT_S", DEFAULT_TIMEOUT_S)))
  args = parser.parse_args()

  params = Params() if Params is not None else None
  reporter = RoadViewerHeartbeatReporter(
    params=params,
    iface=args.iface,
    port=args.port,
    timeout_s=args.timeout,
    heartbeat_interval_s=args.heartbeat_interval,
    dry_run=args.dry_run,
  )

  monitor = NetlinkAddrMonitor()
  print(
    f"[cweb_push] starting road_viewer heartbeat iface={args.iface} port={args.port} "
    f"interval={args.heartbeat_interval:g}s netlink={monitor.available}",
    flush=True,
  )
  try:
    if args.once:
      reporter.step(netlink_event=False)
      return
    reporter.run_forever(monitor=monitor)
  finally:
    monitor.close()


if __name__ == "__main__":
  main()
