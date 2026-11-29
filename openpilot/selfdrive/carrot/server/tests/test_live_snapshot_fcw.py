from __future__ import annotations

from types import SimpleNamespace

from openpilot.selfdrive.carrot.realtime.compact_state import (
  SERVICE_SCHEMAS,
  encode_carrot_state_frame,
)
from openpilot.selfdrive.carrot.server.live_runtime.snapshot import build_live_payload


class _FakeSM:
  def __init__(self, services: dict[str, object]) -> None:
    self.data = services
    self.alive = {name: True for name in services}

  def __getitem__(self, name: str) -> object:
    return self.data[name]


def _make_lead(*, fcw: bool = False) -> SimpleNamespace:
  return SimpleNamespace(
    status=True,
    dRel=15.0,
    yRel=0.1,
    vRel=-3.5,
    aRel=-0.4,
    vLeadK=8.0,
    vLat=0.0,
    aLead=-0.4,
    aLeadK=-0.4,
    modelProb=0.95,
    score=1.0,
    radar=True,
    radarTrackId=12,
    fcw=fcw,
    jLead=0.0,
  )


def test_live_payload_propagates_longitudinal_plan_fcw_to_lead_one() -> None:
  sm = _FakeSM({
    "carState": SimpleNamespace(vEgo=12.0, stockFcw=False),
    "longitudinalPlan": SimpleNamespace(fcw=True, desiredDistance=14.0),
    "radarState": SimpleNamespace(
      leadOne=_make_lead(fcw=False),
      leadTwo=None,
      leadLeft=None,
      leadRight=None,
      leadsLeft=[],
      leadsCenter=[],
      leadsRight=[],
      leadsLeft2=[],
      leadsRight2=[],
      leadsCutIn=[],
    ),
  })

  payload = build_live_payload(sm=sm, repo_flavor="ccnc")
  services = payload["services"]
  assert services["longitudinalPlan"]["fcw"] is True
  assert services["carState"]["stockFcw"] is False
  assert services["radarState"]["leadOne"]["fcw"] is True


def test_live_payload_propagates_stock_fcw_and_clears_when_inactive() -> None:
  sm_stock = _FakeSM({
    "carState": SimpleNamespace(vEgo=12.0, stockFcw=True),
    "longitudinalPlan": SimpleNamespace(fcw=False),
    "radarState": SimpleNamespace(
      leadOne=_make_lead(fcw=False),
      leadTwo=None,
      leadLeft=None,
      leadRight=None,
      leadsLeft=[],
      leadsCenter=[],
      leadsRight=[],
      leadsLeft2=[],
      leadsRight2=[],
      leadsCutIn=[],
    ),
  })
  payload = build_live_payload(sm=sm_stock, repo_flavor="ccnc")
  assert payload["services"]["carState"]["stockFcw"] is True
  assert payload["services"]["radarState"]["leadOne"]["fcw"] is True

  sm_clear = _FakeSM({
    "carState": SimpleNamespace(vEgo=12.0, stockFcw=False),
    "longitudinalPlan": SimpleNamespace(fcw=False),
    "radarState": SimpleNamespace(
      leadOne=_make_lead(fcw=False),
      leadTwo=None,
      leadLeft=None,
      leadRight=None,
      leadsLeft=[],
      leadsCenter=[],
      leadsRight=[],
      leadsLeft2=[],
      leadsRight2=[],
      leadsCutIn=[],
    ),
  })
  cleared = build_live_payload(sm=sm_clear, repo_flavor="ccnc", previous_payload=payload)
  assert cleared["services"]["longitudinalPlan"]["fcw"] is False
  assert cleared["services"]["carState"]["stockFcw"] is False
  assert cleared["services"]["radarState"]["leadOne"]["fcw"] is False


def test_compact_state_encodes_longitudinal_plan_fcw_and_stock_fcw() -> None:
  assert SERVICE_SCHEMAS["longitudinalPlan"][1][-1] == ("fcw", "bool")
  assert SERVICE_SCHEMAS["carState"][1][-1] == ("stockFcw", "bool")

  lp_base = dict(
    accels=[0.0],
    speeds=[10.0],
    jerks=[0.0],
    tFollow=1.2,
    desiredDistance=15.0,
    myDrivingMode=2,
    xState=0,
    trafficState=0,
    longitudinalPlanSource="lead0",
    cruiseTarget=12.0,
  )
  lp_true = encode_carrot_state_frame("longitudinalPlan", SimpleNamespace(**lp_base, fcw=True), sequence=7)
  lp_false = encode_carrot_state_frame("longitudinalPlan", SimpleNamespace(**lp_base, fcw=False), sequence=7)
  assert lp_true[:-1] == lp_false[:-1]
  assert lp_true[-1] == 1 and lp_false[-1] == 0

  cs_base = dict(
    vEgo=10.0,
    aEgo=0.0,
    vEgoCluster=10.0,
    vCruiseCluster=12.0,
    steeringAngleDeg=0.0,
    brakeHoldActive=False,
    softHoldActive=0,
    carrotCruise=0,
    gearStep=3,
    useLaneLineSpeed=0.0,
    brakeLights=False,
    leftBlindspot=False,
    rightBlindspot=False,
    leftLaneLine=0,
    rightLaneLine=0,
    gearShifter="drive",
    leftBlinker=False,
    rightBlinker=False,
    fuelGauge=0.5,
    ureaGauge=0.5,
    tpms=SimpleNamespace(fl=35.0, fr=35.0, rl=35.0, rr=35.0),
    evModeValid=False,
    evModeActive=False,
  )
  cs_true = encode_carrot_state_frame("carState", SimpleNamespace(**cs_base, stockFcw=True), sequence=8)
  cs_false = encode_carrot_state_frame("carState", SimpleNamespace(**cs_base, stockFcw=False), sequence=8)
  assert cs_true[:-1] == cs_false[:-1]
  assert cs_true[-1] == 1 and cs_false[-1] == 0


def test_raw_ws_falls_back_to_python_when_stale_native_returns_short_frame(monkeypatch) -> None:
  from openpilot.cereal import log
  from openpilot.selfdrive.carrot.realtime.transports import raw_ws

  hub = raw_ws.RawWsHub(messaging=None)

  # Simulate a stale compact_state_pyx.so that returns valid short payloads
  # (75B carState without stockFcw, 39B longitudinalPlan without fcw) without raising.
  def _stale_native(service: str, payload: bytes, sequence: int) -> bytes:
    with log.Event.from_bytes(payload, traversal_limit_in_words=2**64 - 1) as ev:
      full = encode_carrot_state_frame(service, getattr(ev, service), sequence)
    return full[:-1]

  monkeypatch.setattr(raw_ws, "encode_compact_frame_native", _stale_native)

  lp_ev = log.Event.new_message(logMonoTime=1_000_000_000, valid=True)
  lp_ev.init("longitudinalPlan").fcw = True
  lp_frame = hub._compact_frame("longitudinalPlan", lp_ev.to_bytes())
  assert lp_frame is not None and len(lp_frame) == 40 and lp_frame[-1] == 1
  assert "longitudinalPlan" in hub._native_stale_services

  lp_ev_clear = log.Event.new_message(logMonoTime=1_020_000_000, valid=True)
  lp_ev_clear.init("longitudinalPlan").fcw = False
  lp_clear = hub._compact_frame("longitudinalPlan", lp_ev_clear.to_bytes())
  assert lp_clear is not None and len(lp_clear) == 40 and lp_clear[-1] == 0

  cs_ev = log.Event.new_message(logMonoTime=1_050_000_000, valid=True)
  cs_ev.init("carState").stockFcw = True
  cs_frame = hub._compact_frame("carState", cs_ev.to_bytes())
  assert cs_frame is not None and len(cs_frame) == 76 and cs_frame[-1] == 1
  assert "carState" in hub._native_stale_services

  cs_ev_clear = log.Event.new_message(logMonoTime=1_070_000_000, valid=True)
  cs_ev_clear.init("carState").stockFcw = False
  cs_clear = hub._compact_frame("carState", cs_ev_clear.to_bytes())
  assert cs_clear is not None and len(cs_clear) == 76 and cs_clear[-1] == 0
