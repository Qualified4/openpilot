"""Run ccnc-hda1 update_lanes (cda210086, hyundaicanfd_ccnc_extension.py:
2711-2776, 24b97bd49) on a fixed sequence of model-present/absent calls and
stock ALERTS_5 values, and print ALERTS_5 after each call as JSON.

usage: python3 -I hdp_alert_golden.py <hda1 tree> > hdp_alert_golden.json
Params is stubbed (its Cython module is not built on M8); update_lanes runs
with lane_color=False so it reads no setting. The lane drawing after the
alert block may raise on the minimal model; that does not touch the alert
state, and the count is printed to stderr.
"""
import json
import sys
import types
from types import SimpleNamespace as NS

tree = sys.argv[1]
sys.path[:0] = [tree + '/opendbc_repo', tree]
stub = types.ModuleType('openpilot.common.params')


class Params:
  def get_int(self, *_a, **_k):
    return 0

  def get_bool(self, *_a, **_k):
    return False

  def get(self, *_a, **_k):
    return None


stub.Params = Params
sys.modules['openpilot.common.params'] = stub
import opendbc.car.hyundai.hyundaicanfd_ccnc_extension as e  # noqa: E402
from opendbc.car import structs  # noqa: E402

e.reset()
CS = NS(out=NS(gearShifter=structs.CarState.GearShifter.drive, leftBlinker=False, rightBlinker=False,
               vEgo=20.0, steeringAngleDeg=0.0, leftBlindspot=False, rightBlindspot=False))


def md_for(present):
  """None: no modelV2; True: inner lines with points; False: empty inner lines."""
  if present is None:
    return None
  lines = [NS(x=[0.0, 10.0], y=([0.0, 0.0] if present else []), z=[0.0, 0.0]) for _ in range(4)]
  return NS(laneLineProbs=[0.9] * 4, laneLines=lines, laneLineStds=[0.1] * 4, roadEdges=lines[:2],
            position=NS(x=[0.0, 10.0], y=[0.0, 0.0]), action=NS(desiredCurvature=0.0))


def run(sequence):
  out, errors = [], 0
  for frame, (present, stock) in enumerate(sequence):
    values = {'ALERTS_5': stock}
    try:
      e.update_lanes(values, CS, md_for(present), 72.0, 0.0, 0, True, lane_color=False, model_lanes=True,
                     frame=frame * 5)
    except Exception:
      errors += 1
    out.append(values['ALERTS_5'])
  return out, errors


seq = ([(True, 0)] * 30 + [(True, 6)] * 10 + [(True, 0)] * 80 + [(False, 0)] * 3 + [(None, 0)] * 2
       + [(True, 0)] * 50 + [(True, 7)] * 5 + [(True, 0)] * 60 + [(False, 0)] * 120 + [(True, 0)] * 10
       + [(False, 0)] * 5)
alerts, errors = run(seq)
print(json.dumps({'source': 'ccnc-hda1 cda210086 hyundaicanfd_ccnc_extension.update_lanes',
                  'sequence': [[p, s] for p, s in seq], 'alerts_5': alerts}))
print('lane drawing errors after the alert block:', errors, file=sys.stderr)
