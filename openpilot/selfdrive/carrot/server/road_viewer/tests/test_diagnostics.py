"""Unit tests for Road Viewer RV1-Diag client, Netlink Heartbeat, and external upload blocking."""
from __future__ import annotations

import asyncio
import hashlib
import hmac
import io
import json
from pathlib import Path
import socket
import struct
import time
import urllib.error
from urllib.parse import urlsplit

import pytest

from openpilot.selfdrive.carrot import cweb_push
from openpilot.selfdrive.carrot import web_upload
from openpilot.selfdrive.carrot.server import config as server_config
from openpilot.selfdrive.carrot.server.features.dashcam import upload as dashcam_upload
from openpilot.selfdrive.carrot.server.road_viewer import config as rv_config
from openpilot.selfdrive.carrot.server.road_viewer import diagnostics
from openpilot.selfdrive.carrot.server.services import auto_update
from openpilot.selfdrive.carrot.server.services import heartbeat
from openpilot.selfdrive.carrot.server.services import popular_values
from openpilot.selfdrive.carrot.server.services import support_discord
from openpilot.selfdrive.carrot.server.services import vision_diag


TEST_CREDS = {
  "url": "https://rv.example.com:18443",
  "device_id": "0123456789abcdef0123456789abcdef",
  "device_secret": "a" * 64,
}


class FakeHTTPResponse:
  def __init__(self, status: int, body: dict | bytes):
    self.status = status
    self._raw = json.dumps(body).encode("utf-8") if isinstance(body, dict) else body

  def read(self) -> bytes:
    return self._raw

  def __enter__(self):
    return self

  def __exit__(self, *_):
    return False


class FakeParams:
  def __init__(self, values: dict | None = None):
    self._values = dict(values or {})

  def get(self, key: str):
    return self._values.get(key)

  def get_bool(self, key: str) -> bool:
    v = self._values.get(key, False)
    if isinstance(v, bool):
      return v
    return str(v).strip().lower() in {"1", "true", "yes", "on"}


# ============================================================================
# 1. RV1 HMAC-SHA256 Signing, Canonical String, ASCII Key, No Query String
# ============================================================================

def test_rv1_signed_headers_canonical_and_ascii_key():
  body = b'{"local_ip":"192.168.1.42","port":7000,"is_onroad":false,"ts":1795920000}'
  headers = diagnostics.signed_headers(
    TEST_CREDS,
    "POST",
    diagnostics.HEARTBEAT_PATH,
    body,
    now=1795920000.9,
    nonce="fixed_nonce_1234567890abcd",
  )

  assert headers["Content-Type"] == "application/json"
  assert headers["X-RV-Device"] == TEST_CREDS["device_id"]
  assert headers["X-RV-Timestamp"] == "1795920000"
  assert len(headers["X-RV-Timestamp"]) == 10
  assert headers["X-RV-Nonce"] == "fixed_nonce_1234567890abcd"

  body_sha = hashlib.sha256(body).hexdigest()
  expected_canonical = (
    f"RV1\n{TEST_CREDS['device_id']}\n1795920000\nfixed_nonce_1234567890abcd\n"
    f"POST\n/api/device/heartbeat\n{body_sha}"
  )
  # Key MUST be 64-byte ASCII secret, NOT hex-decoded 32 bytes.
  expected_ascii_sig = hmac.new(
    TEST_CREDS["device_secret"].encode("ascii"),
    expected_canonical.encode("utf-8"),
    hashlib.sha256,
  ).hexdigest()
  wrong_hex_decoded_sig = hmac.new(
    bytes.fromhex(TEST_CREDS["device_secret"]),
    expected_canonical.encode("utf-8"),
    hashlib.sha256,
  ).hexdigest()

  assert headers["X-RV-Signature"] == expected_ascii_sig
  assert headers["X-RV-Signature"] != wrong_hex_decoded_sig


def test_rv1_rejects_query_string_in_path():
  with pytest.raises(ValueError, match="unexpected_query"):
    diagnostics.signed_headers(TEST_CREDS, "POST", "/api/device/heartbeat?foo=bar", b"{}")

  res = diagnostics.post_signed_json(
    "/api/device/heartbeat?foo=bar",
    {"ok": True},
    max_body_bytes=4096,
    credentials=TEST_CREDS,
  )
  assert res.ok is False
  assert res.error == "unexpected_query"
  assert res.retryable is False


def test_unpaired_skips_silently(tmp_path: Path, monkeypatch):
  monkeypatch.setattr(rv_config, "CREDENTIAL_PATH", tmp_path / "missing_secret.json")
  called = []

  def fail_opener(*args, **kwargs):
    called.append((args, kwargs))
    raise AssertionError("network must not be called when unpaired")

  res = diagnostics.send_heartbeat(
    local_ip="192.168.1.42",
    is_onroad=False,
    opener=fail_opener,
  )
  assert res.ok is False
  assert res.skipped is True
  assert res.error == "disconnected"
  assert called == []


# ============================================================================
# 2. 4 Endpoints: Payload Schemas, Size Caps, Retry + Re-sign, 400/413 Non-Retry
# ============================================================================

def test_crash_payload_schema_and_256kib_cap():
  oversized = "A" * (diagnostics.MAX_CRASH_TMUX_BYTES + 10_000) + "TAIL_MARKER"
  payload = diagnostics.build_crash_payload(
    process_name="controlsd",
    exit_code=-11,
    tmux=oversized,
    ts=1795920001.25,
    event_id="crash-001",
    pid=4321,
    signal_name="SIGSEGV",
    branch="ccnc-hda1",
    commit="bd0c18655",
    car_name="HYUNDAI_IONIQ_5",
  )
  assert payload["process_name"] == "controlsd"
  assert payload["exit_code"] == -11
  assert payload["pid"] == 4321
  assert payload["signal"] == "SIGSEGV"
  assert payload["event_id"] == "crash-001"
  assert payload["branch"] == "ccnc-hda1"
  assert payload["commit"] == "bd0c18655"
  assert payload["car_name"] == "HYUNDAI_IONIQ_5"
  assert payload["ts"] == 1795920001.25
  assert len(payload["tmux"].encode("utf-8")) <= diagnostics.MAX_CRASH_TMUX_BYTES
  assert payload["tmux"].endswith("TAIL_MARKER")


def test_event_payload_schema_and_512kib_cap():
  oversized = "B" * (diagnostics.MAX_EVENT_TMUX_BYTES + 5000) + "END"
  payload = diagnostics.build_event_payload(
    kind="can_error",
    tmux_log=oversized,
    ts=1795920010.0,
    event_id="evt-001",
    message="M" * 6000,
    branch="ccnc-hda1",
    commit="bd0c18655",
    car_name="KIA_EV6",
  )
  assert payload["kind"] == "can_error"
  assert payload["event_id"] == "evt-001"
  assert len(payload["tmux_log"].encode("utf-8")) <= diagnostics.MAX_EVENT_TMUX_BYTES
  assert payload["tmux_log"].endswith("END")
  assert len(payload["message"].encode("utf-8")) <= diagnostics.MAX_EVENT_MESSAGE_BYTES

  with pytest.raises(ValueError, match="invalid event kind"):
    diagnostics.build_event_payload(kind="unknown_kind", tmux_log="x", ts=1795920010.0)


def test_snapshot_payload_schema_and_1mib_cap():
  toggles = {"SmallKey": 1, "HugeKey": "X" * (diagnostics.MAX_SNAPSHOT_TOGGLES_BYTES + 4096)}
  payload = diagnostics.build_snapshot_payload(
    toggle_values=toggles,
    ts=1795920060.0,
    snapshot_id="snap-001",
    trigger="onroad_60s",
    tmux_log="log line",
    branch="ccnc-hda1",
    commit="bd0c18655",
    car_name="HYUNDAI_SONATA",
  )
  assert payload["trigger"] == "onroad_60s"
  assert payload["snapshot_id"] == "snap-001"
  assert "SmallKey" in payload["toggle_values"]
  assert "HugeKey" not in payload["toggle_values"]
  assert len(json.dumps(payload["toggle_values"]).encode("utf-8")) <= diagnostics.MAX_SNAPSHOT_TOGGLES_BYTES


def test_retry_resigns_with_new_nonce_and_timestamp_preserving_event_id():
  seen_requests = []
  sleeps = []
  clock = [1795920100.0]

  def now_fn():
    val = clock[0]
    clock[0] += 2.0
    return val

  def fake_opener(req, timeout):
    seen_requests.append(req)
    assert urlsplit(req.full_url).query == ""
    attempt = len(seen_requests)
    if attempt == 1:
      raise urllib.error.URLError("temporary dns failure")
    if attempt == 2:
      raise urllib.error.HTTPError(
        req.full_url, 429, "Too Many Requests", {}, io.BytesIO(b'{"error":"rate_limited"}'),
      )
    if attempt == 3:
      raise urllib.error.HTTPError(
        req.full_url, 503, "Service Unavailable", {}, io.BytesIO(b'{"error":"storage_error"}'),
      )
    return FakeHTTPResponse(201, {"id": "srv-1", "deduplicated": False})

  res = diagnostics.send_crash(
    process_name="controlsd",
    exit_code=-6,
    tmux="stack trace",
    ts=1795920100.0,
    event_id="fixed-event-id-123",
    retry_delays=(0.5, 1.0, 2.0),
    credentials=TEST_CREDS,
    opener=fake_opener,
    sleep_fn=sleeps.append,
    now_fn=now_fn,
  )

  assert res.ok is True
  assert res.status == 201
  assert res.attempts == 4
  assert sleeps == [0.5, 1.0, 2.0]
  assert len(seen_requests) == 4

  # Same event_id on every attempt, fresh timestamp + fresh nonce + fresh signature every attempt.
  event_ids = {json.loads(req.data.decode("utf-8"))["event_id"] for req in seen_requests}
  timestamps = [req.get_header("X-rv-timestamp") for req in seen_requests]
  nonces = [req.get_header("X-rv-nonce") for req in seen_requests]
  sigs = [req.get_header("X-rv-signature") for req in seen_requests]

  assert event_ids == {"fixed-event-id-123"}
  assert len(set(timestamps)) == 4
  assert len(set(nonces)) == 4
  assert len(set(sigs)) == 4


@pytest.mark.parametrize("status_code,err_code", [(400, "invalid_field"), (413, "request_too_large")])
def test_400_and_413_are_not_retried(status_code: int, err_code: str):
  attempts = []
  sleeps = []

  def fake_opener(req, timeout):
    attempts.append(req)
    raise urllib.error.HTTPError(
      req.full_url, status_code, "Client Error", {},
      io.BytesIO(json.dumps({"error": err_code}).encode("utf-8")),
    )

  res = diagnostics.send_event(
    kind="exception",
    tmux_log="traceback",
    ts=1795920200.0,
    retry_delays=(1.0, 2.0),
    credentials=TEST_CREDS,
    opener=fake_opener,
    sleep_fn=sleeps.append,
  )
  assert res.ok is False
  assert res.status == status_code
  assert res.error == err_code
  assert res.retryable is False
  assert res.attempts == 1
  assert len(attempts) == 1
  assert sleeps == []


# ============================================================================
# 3. Netlink Immediate IP Detection, RFC1918 Filter, 0.5/1/2s Retry, 45s Keepalive
# ============================================================================

@pytest.mark.parametrize("ip,expected", [
  ("10.0.0.1", True),
  ("10.255.255.254", True),
  ("172.16.0.1", True),
  ("172.31.255.254", True),
  ("192.168.0.1", True),
  ("192.168.1.42", True),
  # Non-RFC1918 must be rejected
  ("8.8.8.8", False),
  ("1.1.1.1", False),
  ("100.64.0.1", False),       # CGNAT
  ("100.127.255.254", False),  # CGNAT
  ("172.15.255.255", False),
  ("172.32.0.1", False),
  ("127.0.0.1", False),        # Loopback
  ("169.254.1.2", False),      # Link-local
  ("0.0.0.0", False),
  ("224.0.0.1", False),        # Multicast
  ("192.168.01.1", False),     # Leading zero
  ("::1", False),              # IPv6
  ("fe80::1", False),          # IPv6
  ("http://192.168.1.1", False),
  ("evil.example.com", False),
])
def test_rfc1918_filter(ip: str, expected: bool):
  assert diagnostics.is_rfc1918_ipv4(ip) is expected


def test_heartbeat_skips_public_and_cgnat_ips():
  called = []

  def fail_opener(*args, **kwargs):
    called.append(args)
    raise AssertionError("non-RFC1918 IP must never be sent")

  for bad_ip in ("8.8.8.8", "100.64.10.20", "127.0.0.1", "169.254.10.20"):
    res = diagnostics.send_heartbeat(
      local_ip=bad_ip,
      is_onroad=True,
      credentials=TEST_CREDS,
      opener=fail_opener,
    )
    assert res.ok is False
    assert res.skipped is True
    assert res.error == "invalid_local_ip"
  assert called == []


def test_netlink_monitor_wakes_immediately_on_rtm_newaddr():
  # Simulate a kernel Netlink RTM_NEWADDR message over a local socketpair.
  sock_rx, sock_tx = socket.socketpair()
  try:
    sock_rx.setblocking(False)
    monitor = cweb_push.NetlinkAddrMonitor(sock=sock_rx)
    assert monitor.available is True

    nlmsg = struct.pack("=IHHII", 16, cweb_push.RTM_NEWADDR, 0, 1, 0)
    sock_tx.send(nlmsg)

    t0 = time.monotonic()
    changed = monitor.wait(timeout_s=5.0)
    elapsed = time.monotonic() - t0
    assert changed is True
    assert elapsed < 0.2
  finally:
    sock_rx.close()
    sock_tx.close()


def test_netlink_fallback_when_af_netlink_unavailable(monkeypatch):
  monkeypatch.delattr(cweb_push.socket, "AF_NETLINK", raising=False)
  monitor = cweb_push.NetlinkAddrMonitor()
  assert monitor.available is False

  slept = []
  assert monitor.wait(5.0, sleep_fn=slept.append) is False
  assert slept == [5.0]


def test_heartbeat_reporter_ip_change_fast_retry_and_45s_keepalive():
  now = [100.0]
  current_ip = ["192.168.1.42"]
  params = FakeParams({
    "IsOnroad": False,
    "GitBranch": "ccnc-hda1",
    "GitCommit": "bd0c18655",
    "CarName": "HYUNDAI_IONIQ_5",
  })
  sent_calls = []

  def fake_sender(**kwargs):
    sent_calls.append(kwargs)
    return diagnostics.DiagResult(ok=True, status=200, attempts=1)

  reporter = cweb_push.RoadViewerHeartbeatReporter(
    params=params,
    ip_getter=lambda _iface: current_ip[0],
    sender=fake_sender,
    monotonic_fn=lambda: now[0],
    time_fn=lambda: 1795920000.0 + now[0],
    sleep_fn=lambda _s: None,
  )

  # 1. Initial RFC1918 IP triggers immediate send with 0.5/1.0/2.0s fast retries.
  assert reporter.step(netlink_event=True) is True
  assert len(sent_calls) == 1
  assert sent_calls[-1]["local_ip"] == "192.168.1.42"
  assert sent_calls[-1]["port"] == 7000
  assert sent_calls[-1]["is_onroad"] is False
  assert sent_calls[-1]["retry_delays"] == (0.5, 1.0, 2.0)

  # 2. Same IP & state before 45s -> no send.
  now[0] += 20.0
  assert reporter.step(netlink_event=False) is False
  assert len(sent_calls) == 1

  # 3. At 45s -> auxiliary periodic heartbeat (no retry queue).
  now[0] += 25.0
  assert reporter.step(netlink_event=False) is True
  assert len(sent_calls) == 2
  assert sent_calls[-1]["retry_delays"] == ()

  # 4. State change (is_onroad False -> True) -> immediate auxiliary heartbeat.
  now[0] += 5.0
  params._values["IsOnroad"] = True
  assert reporter.step(netlink_event=False) is True
  assert len(sent_calls) == 3
  assert sent_calls[-1]["is_onroad"] is True
  assert sent_calls[-1]["retry_delays"] == ()

  # 5. Public/CGNAT IP -> ignored, no request sent.
  current_ip[0] = "100.64.1.5"
  assert reporter.step(netlink_event=True) is False
  assert len(sent_calls) == 3

  # 6. New RFC1918 IP via Netlink -> immediate send with 0.5/1.0/2.0s fast retries.
  current_ip[0] = "10.0.0.55"
  assert reporter.step(netlink_event=True) is True
  assert len(sent_calls) == 4
  assert sent_calls[-1]["local_ip"] == "10.0.0.55"
  assert sent_calls[-1]["retry_delays"] == (0.5, 1.0, 2.0)


def test_post_signed_json_sets_cloudflare_safe_user_agent():
  captured_headers = []

  def fake_opener(req, timeout=None):
    captured_headers.append(dict(req.header_items()))
    return FakeHTTPResponse(200, {"ok": True})

  res = diagnostics.send_heartbeat(
    local_ip="10.75.244.106",
    is_onroad=True,
    ts=1795950000.0,
    credentials=TEST_CREDS,
    opener=fake_opener,
  )
  assert res.ok is True
  assert len(captured_headers) == 1
  ua = captured_headers[0].get("User-agent") or captured_headers[0].get("User-Agent")
  assert ua == diagnostics.DEFAULT_USER_AGENT
  assert "Python-urllib" not in ua


def test_heartbeat_reporter_hotspot_switch_disconnect_reconnect_and_backoff():
  now = [100.0]
  current_ip = ["192.168.1.133"]
  params = FakeParams({
    "IsOnroad": False,
    "GitBranch": "ccnc-hda1",
    "GitCommit": "b114e16fc",
    "CarName": "HYUNDAI_IONIQ_5",
  })
  sent_calls = []
  next_result = [diagnostics.DiagResult(ok=True, status=200, attempts=1)]

  def fake_sender(**kwargs):
    sent_calls.append(kwargs)
    return next_result[0]

  reporter = cweb_push.RoadViewerHeartbeatReporter(
    params=params,
    ip_getter=lambda _iface: current_ip[0],
    sender=fake_sender,
    monotonic_fn=lambda: now[0],
    time_fn=lambda: 1795950000.0 + now[0],
    sleep_fn=lambda _s: None,
  )

  # 1. Home Wi-Fi heartbeat succeeds.
  assert reporter.step(netlink_event=False) is True
  assert reporter.last_sent_ip == "192.168.1.133"
  assert len(sent_calls) == 1

  # 2. Network disconnect (no IPv4) -> skips without clearing last_sent_ip.
  now[0] += 60.0
  current_ip[0] = ""
  assert reporter.step(netlink_event=True) is False
  assert reporter.last_sent_ip == "192.168.1.133"
  assert len(sent_calls) == 1

  # 3. Reconnect on phone hotspot (10.75.244.106), initial send fails (e.g. routing/DNS not ready).
  current_ip[0] = "10.75.244.106"
  params._values["IsOnroad"] = True
  next_result[0] = diagnostics.DiagResult(ok=False, status=0, retryable=True, error="unreachable", attempts=4)
  assert reporter.step(netlink_event=True) is False
  assert len(sent_calls) == 2
  assert sent_calls[-1]["local_ip"] == "10.75.244.106"
  assert sent_calls[-1]["retry_delays"] == (0.5, 1.0, 2.0)
  assert reporter.last_sent_ip == "192.168.1.133"

  # Even though >45s elapsed since last_sent_at, next_wait_s must back off instead of 0.0 busy-spin.
  assert reporter.next_wait_s(netlink_available=True) == 5.0

  # 4. After cooldown, hotspot internet is up -> retry succeeds and updates last_sent_ip.
  now[0] += 5.0
  assert reporter.next_wait_s(netlink_available=True) == 0.0
  next_result[0] = diagnostics.DiagResult(ok=True, status=200, attempts=1)
  assert reporter.step(netlink_event=False) is True
  assert len(sent_calls) == 3
  assert sent_calls[-1]["local_ip"] == "10.75.244.106"
  assert sent_calls[-1]["is_onroad"] is True
  assert reporter.last_sent_ip == "10.75.244.106"
  assert reporter.last_failed_at is None
  assert reporter.next_wait_s(netlink_available=True) == 5.0


# ============================================================================
# 4. Verify Zero Automatic Requests to 6 Blocked External Domains / 4 Discord Webhooks
# ============================================================================

def test_all_external_uploads_and_discord_webhooks_are_blocked(monkeypatch):
  # Fail immediately if any urllib or aiohttp network call is attempted.
  def fail_network(*args, **kwargs):
    raise AssertionError(f"blocked external network call attempted: {args} {kwargs}")

  monkeypatch.setattr("urllib.request.urlopen", fail_network)

  # 1. shind0.synology.me heartbeat
  ok, msg = heartbeat.register_my_ip_sync(FakeParams())
  assert ok is False and msg == "disabled"
  app = {}
  asyncio.run(heartbeat.heartbeat_loop(app))
  assert app["hb_last"]["disabled"] is True

  # 2. cpv.jominki354.live popular_values
  assert popular_values._decode_default_base_url() == ""
  assert popular_values._snapshot_url() == ""
  assert popular_values._popular_url() == ""
  assert popular_values.start_popular_value_upload({"http": object()}) is None
  assert asyncio.run(popular_values.popular_value_upload_once(object())) is False
  assert asyncio.run(popular_values.download_popular_values_once(object())) is None

  # 3. cwp.jominki354.live auto_update notify
  asyncio.run(auto_update._notify_cwp("deadbeef"))

  # 4. upload.shind0.synology.me & tmux.carrotpilot.app web_upload defaults
  assert web_upload.DEFAULT_WEB_UPLOAD_URL == ""
  assert web_upload.DEFAULT_TMUX_WEB_UPLOAD_URL == ""
  assert web_upload.tmux_web_target({}) == ("", {})
  assert web_upload.carrot_logs_web_target() == ("", {})
  assert web_upload.post_tmux_web("https://upload.shind0.synology.me/api/v1/tmux/upload", {}, {}, "/nonexistent", post=fail_network) is None
  assert web_upload.post_tmux_web("https://tmux.carrotpilot.app/upload", {}, {}, "/nonexistent", post=fail_network) is None

  # 5. All 4 obfuscated Discord webhooks blocked
  assert server_config.DASHCAM_DEFAULT_DISCORD_WEBHOOK == ""
  assert server_config.VISION_DIAG_DEFAULT_DISCORD_WEBHOOK == ""
  assert dashcam_upload.discord_webhook_url(FakeParams()) == ""
  assert asyncio.run(dashcam_upload.send_discord_webhook("https://discord.com/api/webhooks/1/x", {}))["disabled"] is True
  assert vision_diag.vision_diag_discord_webhook_url(FakeParams()) == ""
  assert support_discord.support_discord_webhook_url() == ""
  assert asyncio.run(support_discord.send_support_webhook(None, {}))["disabled"] is True


def test_no_blocked_external_domains_in_active_modules():
  root = Path(__file__).resolve().parents[6]
  checked_files = [
    root / "openpilot/selfdrive/carrot/server/services/heartbeat.py",
    root / "openpilot/selfdrive/carrot/cweb_push.py",
    root / "openpilot/selfdrive/carrot/server/services/popular_values.py",
    root / "openpilot/selfdrive/carrot/server/services/auto_update.py",
    root / "openpilot/selfdrive/carrot/server/services/support_discord.py",
    root / "openpilot/selfdrive/carrot/server/features/dashcam/upload.py",
    root / "openpilot/selfdrive/carrot/server/services/vision_diag.py",
    root / "openpilot/selfdrive/carrot/server/config.py",
    root / "openpilot/selfdrive/carrot/carrot_man.py",
    root / "openpilot/system/manager/process_crash.py",
  ]
  forbidden_literals = (
    "api_heartbeat.php",
    "cwp.jominki354.live/report",
    "cwp.jominki354.live/heartbeat",
    "cpv.jominki354.live/api",
    "upload.shind0.synology.me/api",
    "tmux.carrotpilot.app/upload",
    "discord.com/api/webhooks",
  )
  for path in checked_files:
    text = path.read_text(encoding="utf-8")
    for literal in forbidden_literals:
      assert literal not in text, f"{literal} unexpectedly found in {path}"
