"""Run ccnc-hda1 laneless_centering.py (cda210086) on fixed input sequences and
write the inputs and outputs as JSON for the Rust golden test.

usage: python3 -I centering_golden.py <hda1 tree> <out.json>
"""
import json
import math
import random
import sys
from types import SimpleNamespace as NS

sys.path.insert(0, sys.argv[1] + '/openpilot/selfdrive/controls/lib')
import laneless_centering as lc  # noqa: E402

XS = [round(192.0 * (i / 32.0) ** 2, 4) for i in range(33)]

frames = []      # unique lane geometries (or None)
frame_index = {}


def add_frame(frame):
  key = json.dumps(frame)
  if key not in frame_index:
    frame_index[key] = len(frames)
    frames.append(frame)
  return frame_index[key]


def lane(centre=0.0, path=0.0, kappa=0.0, inside=0.0, width=3.5, probs=(0.9, 0.9), stds=(0.0, 0.0),
         widen=0.0, right_scale=1.0, shift=0.0):
  def c(x):
    return kappa * x * x / 2.0 + centre + shift
  rx = [round(x * right_scale, 4) for x in XS]
  r4 = lambda v: [round(y, 4) for y in v]
  return {
    'lx': XS, 'ly': r4([c(x) - width / 2 - widen * x for x in XS]),
    'rx': rx, 'ry': r4([c(x) + width / 2 + widen * x for x in rx]),
    'px': XS, 'py': r4([c(x) - centre - shift + path + inside * (1 if kappa >= 0 else -1) * min(x / 10.0, 1.0) for x in XS]),
    'probs': list(probs), 'stds': list(stds),
  }


def step(f, v, k=0.0, s=1.0, fid=0, desire=0, lcs=0, ds=(), lb=False, rb=False, sp=False, lbs=False, rbs=False,
         atc='', ll=(), lr=(), rv=True):
  return {'f': None if f is None else add_frame(f), 'v': v, 'k': k, 's': s, 'fid': fid, 'desire': desire,
          'lcs': lcs, 'ds': list(ds), 'lb': lb, 'rb': rb, 'sp': sp, 'lbs': lbs, 'rbs': rbs, 'atc': atc,
          'll': [list(x) for x in ll], 'lr': [list(x) for x in lr], 'rv': rv}


def to_md(st):
  f = None if st['f'] is None else frames[st['f']]
  if f is None:
    lines = [NS(x=XS, y=[0.0] * 33)] * 2
    probs, stds, px, py = [0.9] * 2, [0.0] * 2, XS, [0.0] * 33
  else:
    lines = [NS(x=XS, y=[-5.0] * 33), NS(x=f['lx'], y=f['ly']), NS(x=f['rx'], y=f['ry']), NS(x=XS, y=[5.0] * 33)]
    probs = [0.5, f['probs'][0], f['probs'][1], 0.5]
    stds = [0.5, f['stds'][0], f['stds'][1], 0.5]
    px, py = f['px'], f['py']
  return NS(laneLines=lines, laneLineProbs=probs, laneLineStds=stds, position=NS(x=px, y=py),
            action=NS(desiredCurvature=st['k']), frameId=st['fid'],
            meta=NS(desireState=st['ds'], desire=NS(raw=st['desire']), laneChangeState=NS(raw=st['lcs'])))


def lead(l):
  status, radar, d, y, vl, vlat = l
  return NS(status=status, radar=radar, dRel=d, yRel=y, vLead=vl, vLat=vlat)


def run(steps):
  c = lc.LanelessCentering()
  out = []
  for st in steps:
    c.strength = lc.strength_from_param(st['s'] * 100.0)
    cs = NS(leftBlinker=st['lb'], rightBlinker=st['rb'], steeringPressed=st['sp'],
            leftBlindspot=st['lbs'], rightBlindspot=st['rbs'])
    rs = NS(leadsLeft=[lead(x) for x in st['ll']], leadsRight=[lead(x) for x in st['lr']])
    ret = c.update(to_md(st), cs, rs, st['atc'], st['v'], radar_valid=st['rv'])
    lo, hi = c.curvature_limits
    g = lambda x: None if math.isinf(x) else float('%.12g' % x)  # 12 significant digits; +-inf as null
    out.append([g(ret), g(c.accel_out), c.block, g(lo), g(hi)])
  return out


V = 70 / 3.6
scen = {}
base = lane(centre=-0.19)
centred = lane()


def rep(st, n):
  return [st] * n


scen['ramp_in_driver_out'] = rep(step(base, V), 200) + rep(step(base, V, sp=True), 30) + rep(step(base, V), 150)
scen['blinker_rest'] = rep(step(base, V), 150) + rep(step(base, V, lb=True), 20) + rep(step(base, V), 200)
scen['desire_atc'] = (rep(step(base, V), 150) + rep(step(base, V, ds=[0, 0, 0, 0.15, 0, 0, 0]), 10)
                      + rep(step(base, V), 150) + rep(step(base, V, atc='turn left prepare'), 50)
                      + rep(step(base, V, atc='turn left'), 10) + rep(step(base, V, desire=1), 5)
                      + rep(step(base, V, lcs=1), 5) + rep(step(base, V, ds=[0, 0.1, 0.1, 0, 0, 0, 0]), 5)
                      + rep(step(base, V), 150))
scen['speed'] = rep(step(base, 25 / 3.6), 50) + rep(step(base, V), 120) + rep(step(base, 25 / 3.6), 60)
scen['curvature'] = (rep(step(lane(centre=-0.19, kappa=0.03), 50 / 3.6, k=0.03), 50)
                     + rep(step(lane(centre=-0.19, kappa=0.015, probs=(0.55, 0.55)), 50 / 3.6, k=0.015), 50)
                     + rep(step(lane(centre=-0.19, kappa=0.015, probs=(0.8, 0.8)), 50 / 3.6, k=0.015), 150))
scen['prob_width_offset'] = (rep(step(lane(centre=-0.19, probs=(0.3, 0.9)), V), 50)
                             + rep(step(base, V), 150)
                             + rep(step(lane(centre=-0.19, width=4.6), V), 60)
                             + rep(step(base, V), 50)
                             + rep(step(lane(centre=-0.85), V), 60))
scen['jump'] = rep(step(base, V), 200) + rep(step(lane(centre=-0.19, shift=-0.8), V), 150)
scen['std'] = (rep(step(base, V), 150) + rep(step(lane(centre=-0.19, stds=(0.3, 0.1)), V), 100)
               + rep(step(lane(centre=-0.19, stds=(0.1, 0.45)), V), 60) + rep(step(base, V), 50))
merge_view = rep(step(base, V, fid=1), 150) + rep(step(lane(centre=-0.19, widen=0.01), V, fid=2), 50)
merge_time = []
for i in range(60):
  merge_time += rep(step(lane(centre=-0.19, width=3.0 + 0.02 * i), V, fid=10 + i), 5)
scen['merge'] = merge_view + rep(step(base, V, fid=3), 60) + merge_time + rep(step(base, V, fid=100), 100)
scen['input'] = rep(step(base, V), 150) + rep(step(None, V), 20) + rep(step(base, V), 150)
scen['off'] = rep(step(base, V), 200) + rep(step(base, V, s=0.0), 80) + rep(step(base, V, s=1.5), 150)
scen['sure_curve'] = rep(step(lane(kappa=1 / 95, inside=1.2, probs=(0.8, 0.8)), 55 / 3.6, k=1 / 95), 300)
scen['strength2_curve'] = rep(step(lane(kappa=-1 / 150, inside=0.5), 50 / 3.6, k=-1 / 150, s=2.0), 300)
scen['separate_x'] = rep(step(lane(centre=-0.19, right_scale=1.01, kappa=1 / 300), V, k=1 / 300), 200)

# side traffic: the correction here is negative (toward the left, leadsLeft) for base
close = (True, True, 2.0, 2.0, 20.0, 0.0)      # 2.0 m left of the car
far = (True, True, 2.0, 3.2, 20.0, 0.0)        # enough clearance from the centre
inward = (True, True, 2.0, 3.2, 20.0, -0.3)
behind = (True, True, -4.0, 3.2, 20.0, 0.1)
slow = (True, True, 2.0, 2.0, 1.0, 0.0)        # not traffic (vLead <= 2)
ahead = (True, True, 9.0, 3.4, 20.0, 0.0)      # beyond the BSD range
scen['side'] = (rep(step(base, V), 200) + rep(step(base, V, ll=[close]), 60) + rep(step(base, V), 100)
                + rep(step(base, V, ll=[far]), 100) + rep(step(base, V, ll=[inward]), 30)
                + rep(step(base, V, ll=[far, behind]), 60) + rep(step(base, V, ll=[far], rv=False), 30)
                + rep(step(base, V, ll=[slow]), 50) + rep(step(base, V, lr=[close]), 50)
                + rep(step(base, V, ll=[(False, True, 2.0, 3.2, 20.0, 0.0)]), 30)
                + rep(step(base, V, ll=[(True, True, 2.0, 0.0, 20.0, 0.0)]), 20)
                + rep(step(base, V), 100)
                + rep(step(base, V, ll=[(True, True, 2.0, 2.74, 20.0, 0.0)]), 40)  # 2.55 m: just short
                + rep(step(base, V, ll=[(True, True, 2.0, 2.84, 20.0, 0.0)]), 40))  # 2.65 m: room
scen['bsd'] = (rep(step(base, V), 200) + rep(step(base, V, lbs=True), 30) + rep(step(base, V), 80)
               + rep(step(base, V, lbs=True, ll=[far]), 60) + rep(step(base, V, lbs=True, ll=[ahead]), 40)
               + rep(step(base, V, rbs=True), 40) + rep(step(base, V), 100))
right_base = lane(centre=0.25)
scen['side_right'] = (rep(step(right_base, V), 200) + rep(step(right_base, V, lr=[(True, True, 1.0, -3.4, 20.0, 0.0)]), 100)
                      + rep(step(right_base, V, lr=[(True, True, 1.0, -2.2, 20.0, 0.0)]), 60)
                      + rep(step(right_base, V, rbs=True, lr=[(True, True, 1.0, -3.4, 20.0, 0.2)]), 60))

rng = random.Random(20261130)


def fuzz(n):
  out = []
  fid = 0
  st = step(base, V)
  for i in range(n):
    if i % 10 == 0:
      fid += 1
      kappa = rng.choice([0.0, 0.0, 1 / 200, -1 / 120, 1 / 70])
      geom = lane(centre=round(rng.uniform(-0.5, 0.5), 3), path=round(rng.uniform(-0.3, 0.3), 3), kappa=kappa,
                  inside=round(rng.uniform(0.0, 0.6), 3), width=rng.choice([3.5, 3.5, 3.3, 2.5]),
                  probs=(rng.choice([0.9, 0.7, 0.55, 0.45]), rng.choice([0.9, 0.8, 0.6])),
                  stds=(rng.choice([0.05, 0.1, 0.25, 0.35]), 0.1))
      if rng.random() < 0.03:
        geom = None
      leads = []
      if rng.random() < 0.3:
        leads.append((True, rng.random() < 0.9, rng.uniform(-6, 11), rng.uniform(1.5, 4.0),
                      rng.choice([1.0, 15.0, 25.0]), rng.choice([0.0, 0.2, -0.2])))
      st = step(geom, rng.choice([V, V, 50 / 3.6, 7.0, 0.0]), k=kappa * rng.uniform(0.8, 1.2),
                s=rng.choice([1.0, 1.0, 1.5, 2.0, 0.0]), fid=fid,
                lb=rng.random() < 0.02, sp=rng.random() < 0.03, lbs=rng.random() < 0.05,
                rbs=rng.random() < 0.05, atc=rng.choice(['', '', '', 'none', 'turn right']),
                ll=leads if rng.random() < 0.5 else (), lr=leads if rng.random() >= 0.5 else (),
                rv=rng.random() < 0.95)
    out.append(st)
  return out


scen['fuzz'] = fuzz(1200)

result = {'source': 'ccnc-hda1 cda210086 openpilot/selfdrive/controls/lib/laneless_centering.py',
          'frames': frames, 'scenarios': []}
for name, steps in scen.items():
  result['scenarios'].append({'name': name, 'steps': steps, 'out': run(steps)})


def dedupe(obj):
  # steps repeat; store each scenario as unique step dicts plus indices
  for s in obj['scenarios']:
    uniq, idx, keys = [], [], {}
    for st in s['steps']:
      k = json.dumps(st, sort_keys=True)
      if k not in keys:
        keys[k] = len(uniq)
        uniq.append(st)
      idx.append(keys[k])
    s['inputs'] = uniq
    s['steps'] = idx


dedupe(result)
with open(sys.argv[2], 'w') as fh:
  json.dump(result, fh, separators=(',', ':'), allow_nan=False)
total = sum(len(s['steps']) for s in result['scenarios'])
blocks = 0
for s in result['scenarios']:
  for o in s['out']:
    blocks |= o[2]
print('scenarios', len(result['scenarios']), 'steps', total, 'block bits seen', lc.block_names(blocks))
