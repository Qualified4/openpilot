"""Safety-distance following gap: the gap level (1-4) picks how hard the lead may brake.

d_min = REACTION * v + v^2 / (2 * EGO_MAX_DECEL) - v_lead^2 / (2 * lead_decel) + stop_distance

d_min is the gap from which ego, braking at its own limit after REACTION, still stops behind a
lead that brakes at `lead_decel` (LEAD_DECELS, one per level). It is used for a lead with status in
ACC mode at a known gap level; a missing lead (the MPC's fake far lead), blended (e2e) mode and an
unknown level keep the TF computation. Where such a lead is the binding MPC obstacle it replaces
the TF distance: tF -> REACTION, comfort_brake -> EGO_MAX_DECEL, the lead's stopped equivalence
uses lead_decel instead of 2.5 and the danger factor is 1.0, so the danger zone starts at d_min.
Cruise, traffic-stop and Tesla-stop obstacles keep the TF values. Because the two kinds subtract
different distances, the MPC compares obstacles by their targets (target_offsets()), not by raw value.

The comfort target (cost reference only) is
  d_min + comfort_time(level) * v + closing,
  closing = CLOSING_TIME * (v - v_lead)+ + (v^2 - v_lead^2)+ * (1 / (2 * comfort_brake) - 1 / (2 * EGO_MAX_DECEL)):
closing on a slower or stopping lead, ego plans to shed the speed difference at comfort_brake, not at
its limit, and keeps CLOSING_TIME per m/s of closing speed, so it starts braking earlier. At equal
speed closing is 0, so the steady following gap is d_min + comfort_time * v. comfort_time is COMFORT_TIMES
per level at every speed; a level change ramps it with the lead decel.
Taking the closing terms off with the gap above the steady target was replayed and dropped: departures that
open the gap re-closed it (gap falling > 2 m after its peak: 15 -> 20 % of 20 departures) and level 2
steady-following brake entries rose 1.95 -> 2.16 per minute. Pulling in less of the lead-decel preview with that
gap was dropped too: with option C level 1 it re-closed 31 % of 58 departures (19 % without it).
The whole comfort margin fades out between the COMFORT_FADE_SPEEDS (ego speed), so the car stops at
d_min, i.e. at the stop distance, behind a stopped lead. While ego brakes hard (COMFORT_FADE_ACCELS)
the margin stays full.

A lead that cuts in closer than the steady comfort target at about ego speed or faster (closing at most
CUTIN_CLOSING_MAX) and is not braking gets a cut-in credit equal to the shortfall beyond the comfort
cushion (comfort_time * v); the credit then shrinks at CUTIN_RECOVER_RATE, so the gap is reopened
gradually instead of braking for it at once. The credit moves the lead obstacle, and with it the
danger floor d_min, back, but never below the TF danger floor (LEAD_DANGER_FACTOR x TF distance -
v_lead^2 / (2 x COMFORT_BRAKE)), and lowers the cost reference to max(TF following target, comfort
target - credit): with a credit the plan is never looser than the TF one.
It ends at once if that lead brakes, and
a track id change of what looks like the same car (distance within SAME_LEAD_DISTANCE of the last
lead), a lead seen again within CUTIN_HOLD_EXPIRE after a dropout or the lead found after a lane change
get none. Only radar track ids (>= 0) identify the same car. Lane changes keep their own credit.
"""

import math
from typing import NamedTuple

import numpy as np

from opendbc.car.interfaces import ACCEL_MIN

# The planner never requests more braking than ACCEL_MIN = -4.0 (opendbc/car/interfaces.py;
# Hyundai CarControllerParams.ACCEL_MIN is also -4.0), so that is ego's assumed maximum.
EGO_MAX_DECEL = -ACCEL_MIN
# s x v above d_min for the steady comfort target per level (1-4), at every speed; a level change blends them
# with the lead decel. Owner's choice C (work/drive-20261125/REPORT_GAP47D_KO.md): level 1 at about the old
# TF level 1 gap (equal speed, stop distance 3.7 m: 30/50/80/100 km/h 9.6/14.1/21.8/27.4 m), level 4 as before
# (16.0/29.0/55.7/78.3 m). Level 1 keeps less margin for a lead braking harder than assumed than 0a704cf3
# (synthetic F50 -6: 1.51 -> -3.90 m), still 0.45-0.85 m more than the old TF level 1 in all 9 hard stops.
COMFORT_TIMES = (0.05, 0.20, 0.30, 0.35)
DANGER_FACTOR = 1.0        # d_min is already the minimum, so no 0.8 shrink
LEAD_DECEL_INV_RATE = 0.025  # 1/(m/s^2) per s: a level change that lengthens the gap (4.25 -> 8) takes 4.4 s
LEAD_DECEL_MIN = 3.0         # m/s^2 minimum configurable assumed lead braking
LEAD_DECEL_MAX = 10.0        # m/s^2 maximum configurable assumed lead braking
LEAD_DECELS = (4.25, 5.0, 6.5, 8.0)  # m/s^2 default assumed lead braking for gap levels 1-4
REACTION = 0.6             # s from the lead's braking until ego's braking starts
GAP_LEVELS = len(LEAD_DECELS)


def clamp_lead_decel(value, default):
  """Clamp a configured assumed lead deceleration to [LEAD_DECEL_MIN, LEAD_DECEL_MAX]."""
  try:
    v = float(value)
  except (TypeError, ValueError):
    return float(default)
  if not math.isfinite(v):
    return float(default)
  return float(np.clip(v, LEAD_DECEL_MIN, LEAD_DECEL_MAX))
CLOSING_TIME = 1.0         # s x closing speed (v - v_lead)+ for stopped lead (100% preserved)
CLOSING_TIME_MOVING = 0.45 # s x closing speed for moving lead (prevents highway desD pumping/porpoising)
CLOSING_MOVING_LEAD_SPEEDS = (0.5, 4.0)  # m/s: smooth transition from stopped-lead to moving-lead closing
CLOSING_CROSS_WEIGHT = 0.45  # weight on moving-lead cross term 2*v_lead*(v - v_lead)+ in comfort_margin
CUTIN_RECOVER_RATE = 1.5   # m/s the cut-in credit shrinks by
CUTIN_CLOSING_MAX = 1.5    # m/s: only a cut-in at about ego speed (or faster) gets the credit
CUTIN_LEAD_ACCEL_MIN = -0.5  # m/s^2: a braking cut-in gets none, and braking later cancels it
SAME_LEAD_DISTANCE = 1.5   # m: a new track id this close to the last lead's distance is the same car
# m/s: broadband monotonic smoothstep fade of comfort margin so the mid-speed over-deceleration
# belly flattens without increasing peak decel and without a 3 m/s cliff that flips gapErr > 0.
COMFORT_FADE_SPEEDS = (0.8, 5.2)
# m/s^2: preserve full comfort margin only during genuine emergency hard braking (<= -2.4..-2.9),
# eliminating the positive feedback loop during normal -1.5..-2.0 m/s^2 city stops.
COMFORT_FADE_ACCELS = (-2.9, -2.4)
# Active-braking low-speed parabolic landing constants (eliminate 0.60*v exponential creep tail
# once brake hydraulic pressure is already established and the lead is stopped/crawling).
STOP_LANDING_BRAKE_ACCELS = (0.15, 0.50)   # -a_ego range where brake deadtime is already gone
STOP_LANDING_EGO_SPEEDS = (0.40, 3.00)     # ego speed window for parabolic landing transition
STOP_LANDING_LEAD_SPEEDS = (0.30, 1.50)    # lead speed window (stopped / crawling lead)
STOP_LANDING_REACTION_REDUCTION = 0.92     # 0.60 s -> 0.048 s linear tail attenuation
STOP_LANDING_MIN_DECEL = 0.80              # m/s^2 minimum parabolic landing decel
STOP_LANDING_LAMP_MARGIN = 0.25            # m/s^2 margin above |a_lamp(theta)|
CUTIN_HOLD_EXPIRE = 2.0    # s without a lead after which the last lead is forgotten


def _smoothstep(u):
  t = np.clip(u, 0.0, 1.0)
  return t * t * (3.0 - 2.0 * t)


class LeadGap(NamedTuple):
  """MPC lead-node parameters."""
  t_follow: float
  comfort_brake: float
  danger_factor: float
  inv_lead_decel: float
  comfort_time: float       # at the current ego speed (cut-in cushion, TF equivalents)
  closing_factor: float = 0.0
  closing_time: float = 0.0
  fade_weight: float = 1.0  # how much of the low-speed comfort fade applies (COMFORT_FADE_ACCELS)


class GapSafeState:
  """Lengthening the gap ramps in (like the TF ramp); shortening it applies at once."""

  def __init__(self):
    self.inv_lead_decel = None

  @property
  def active(self):
    return self.inv_lead_decel is not None

  def update(self, *, enabled, lead_decel, snap, dt):
    if not enabled or not math.isfinite(lead_decel) or not math.isfinite(dt) or dt <= 0.0:
      self.__init__()
      return
    target = 1.0 / float(lead_decel)
    if snap or self.inv_lead_decel is None or target >= self.inv_lead_decel:
      self.inv_lead_decel = target
    else:
      self.inv_lead_decel = max(target, self.inv_lead_decel - LEAD_DECEL_INV_RATE * dt)

  def lead_gap(self, *, comfort_brake, v_ego=0.0, a_ego=0.0):
    w_emerg = float(_smoothstep((-float(a_ego) - abs(COMFORT_FADE_ACCELS[1]))
                                / (abs(COMFORT_FADE_ACCELS[0]) - abs(COMFORT_FADE_ACCELS[1]))))
    return LeadGap(
      t_follow=REACTION,
      comfort_brake=EGO_MAX_DECEL,
      danger_factor=DANGER_FACTOR,
      inv_lead_decel=self.inv_lead_decel,
      comfort_time=level_comfort_time(self.inv_lead_decel),
      closing_factor=max(0.0, 1.0 / (2.0 * comfort_brake) - 1.0 / (2.0 * EGO_MAX_DECEL)),
      closing_time=CLOSING_TIME,
      fade_weight=1.0 - w_emerg,
    )


def level_comfort_time(inv_lead_decel):
  """Comfort time for a (possibly ramping) lead decel: levels blend like the decel."""
  level = float(np.clip(1.0 / inv_lead_decel, LEAD_DECELS[0], LEAD_DECELS[-1]))
  return float(np.interp(level, LEAD_DECELS, COMFORT_TIMES))


def comfort_times(v_ego, gap: LeadGap):
  return gap.comfort_time


def stopped_equivalence(v_lead, gap: LeadGap):
  return v_lead**2 * gap.inv_lead_decel / 2.0


def safe_distance(v_ego, gap: LeadGap, stop_distance):
  return v_ego**2 / (2.0 * gap.comfort_brake) + gap.t_follow * v_ego + stop_distance


def min_distance(v_ego, v_lead, gap: LeadGap, stop_distance):
  """Danger-zone floor (d_min when fully blended)."""
  return gap.danger_factor * safe_distance(v_ego, gap, stop_distance) - stopped_equivalence(v_lead, gap)


def comfort_margin(v_ego, v_lead, gap: LeadGap):
  """Comfort target above d_min: comfort time plus closing margin.

  Preserves 100% of stopped-lead (v_lead == 0) closing margin while attenuating the
  moving-lead cross term 2*v_lead*(v_ego - v_lead)+ and linear closing time so small
  lead slowdowns at speed do not cause desired_distance pumping / porpoising.
  It fades out between the COMFORT_FADE_SPEEDS, so near standstill the target is d_min alone, unless
  ego brakes hard (gap.fade_weight)."""
  v_ego = np.maximum(v_ego, 0.0)
  v_lead = np.maximum(v_lead, 0.0)
  dv = np.maximum(0.0, v_ego - v_lead)
  w_moving = _smoothstep((v_lead - CLOSING_MOVING_LEAD_SPEEDS[0])
                         / (CLOSING_MOVING_LEAD_SPEEDS[1] - CLOSING_MOVING_LEAD_SPEEDS[0]))
  eff_closing_time = gap.closing_time * (1.0 - w_moving * (1.0 - CLOSING_TIME_MOVING / max(CLOSING_TIME, 1e-6)))
  eff_dv_sq = dv * dv + CLOSING_CROSS_WEIGHT * 2.0 * v_lead * dv
  closing = gap.closing_factor * eff_dv_sq + eff_closing_time * dv
  margin = comfort_times(v_ego, gap) * v_ego + closing
  return margin * fade(v_ego, gap)


def fade(v_ego, gap: LeadGap):
  s_v = _smoothstep((v_ego - COMFORT_FADE_SPEEDS[0]) / (COMFORT_FADE_SPEEDS[1] - COMFORT_FADE_SPEEDS[0]))
  return 1.0 - gap.fade_weight * (1.0 - s_v)


def stopping_landing_weight(v_ego, v_lead, a_ego):
  """Node-wise weight w_stop in [0, 1] active only while already braking behind a stopped/crawling lead."""
  if not math.isfinite(float(a_ego)):
    return np.zeros_like(np.asarray(v_ego, dtype=float)) if np.ndim(v_ego) > 0 else 0.0
  alpha_brk = float(_smoothstep((-float(a_ego) - STOP_LANDING_BRAKE_ACCELS[0])
                                / (STOP_LANDING_BRAKE_ACCELS[1] - STOP_LANDING_BRAKE_ACCELS[0])))
  if alpha_brk <= 0.0:
    return np.zeros_like(np.asarray(v_ego, dtype=float)) if np.ndim(v_ego) > 0 else 0.0
  v_e = np.maximum(v_ego, 0.0)
  v_l = np.maximum(v_lead, 0.0)
  w_v = 1.0 - _smoothstep((v_e - STOP_LANDING_EGO_SPEEDS[0])
                          / (STOP_LANDING_EGO_SPEEDS[1] - STOP_LANDING_EGO_SPEEDS[0]))
  w_l = 1.0 - _smoothstep((v_l - STOP_LANDING_LEAD_SPEEDS[0])
                          / (STOP_LANDING_LEAD_SPEEDS[1] - STOP_LANDING_LEAD_SPEEDS[0]))
  return alpha_brk * w_v * w_l


def stopping_reaction_time(v_ego, v_lead, a_ego, base_reaction=REACTION):
  """Effective per-node reaction time: 0.60 s while cruising, smoothly attenuated to 0.048 s during active stop landing."""
  w = stopping_landing_weight(v_ego, v_lead, a_ego)
  return base_reaction * (1.0 - STOP_LANDING_REACTION_REDUCTION * w)


def parabolic_landing_margin(v_ego, v_lead, a_ego, a_lamp=-0.45):
  """Parabolic cost-reference landing margin replacing the 0.60*v exponential creep tail."""
  w = stopping_landing_weight(v_ego, v_lead, a_ego)
  a_land = max(STOP_LANDING_MIN_DECEL, abs(float(a_lamp)) + STOP_LANDING_LAMP_MARGIN)
  v_e = np.maximum(v_ego, 0.0)
  coeff = max(0.0, 1.0 / (2.0 * a_land) - 1.0 / (2.0 * EGO_MAX_DECEL))
  return w * (v_e * v_e) * coeff


def steady_distance(v_ego, v_lead, gap: LeadGap, stop_distance):
  """Comfort target without the closing terms: d_min + comfort time (faded)."""
  v = max(0.0, float(v_ego))
  return float(min_distance(v, v_lead, gap, stop_distance) + comfort_times(v, gap) * v * fade(v, gap))


def desired_distance(v_ego, v_lead, gap: LeadGap, stop_distance):
  """Comfort target, the same quantity desired_follow_distance() gives in TF mode."""
  return safe_distance(v_ego, gap, stop_distance) - stopped_equivalence(v_lead, gap) + comfort_margin(v_ego, v_lead, gap)


def equivalent_t_follow(v_ego, gap: LeadGap):
  """(steady-following target - stop distance) / v, for code that reads a gap as TF seconds."""
  v = max(0.0, float(v_ego))
  return max(0.0, gap.t_follow + float(comfort_times(v, gap)) + v * (1.0 / (2.0 * gap.comfort_brake) - gap.inv_lead_decel / 2.0))


def target_offset(v_ego, gap: LeadGap, t_follow, comfort_brake, stop_distance, lead_t_follow=None):
  """How much more a lead obstacle under `gap` subtracts than a TF obstacle, at ego speeds v_ego.

  obstacle - target_offset() puts a gap-safe lead obstacle on the TF obstacles' scale, so the
  smallest value is the obstacle with the closest target."""
  v = np.maximum(v_ego, 0.0)
  t_react = gap.t_follow if lead_t_follow is None else lead_t_follow
  lead_safe = v**2 / (2.0 * gap.comfort_brake) + t_react * v + stop_distance
  return lead_safe - (v**2 / (2.0 * comfort_brake) + t_follow * v + stop_distance)


class CutinCredit:
  """Credit (m) for a lead that cut in inside the comfort target; it only shrinks."""

  def __init__(self):
    self.track_id = None
    self.distance = None
    self.credit = 0.0
    self.hold_time = 0.0

  def reset(self):
    self.__init__()
    return 0.0

  def hold(self, dt=0.0):
    """No credit now (no lead, lane change, not engaged); the last lead is kept for CUTIN_HOLD_EXPIRE,
    so it gets none on return within that time."""
    self.credit = 0.0
    self.hold_time += max(0.0, float(dt)) if math.isfinite(dt) else 0.0
    if self.hold_time > CUTIN_HOLD_EXPIRE:
      self.track_id, self.distance = None, None
    return 0.0

  def update(self, *, enabled, track_id, distance, desired, closing_speed, lead_accel, cushion, dt, grant=True):
    """desired: the steady comfort target (no closing terms)."""
    if not enabled or not math.isfinite(distance) or not math.isfinite(desired):
      return self.reset()
    braking = not lead_accel >= CUTIN_LEAD_ACCEL_MIN
    same_lead = (track_id is not None and track_id >= 0 and track_id == self.track_id) or (
      self.distance is not None and abs(float(distance) - self.distance) < SAME_LEAD_DISTANCE)
    self.track_id, self.distance = track_id, float(distance)
    self.hold_time = 0.0  # the lead is seen
    if not grant:
      self.credit = 0.0
      return 0.0
    if not same_lead:
      # A new lead: credit the shortfall only for a non-braking lead at about ego speed or faster;
      # a closing or braking cut-in gets the full response at once.
      fits = closing_speed <= CUTIN_CLOSING_MAX and not braking
      # The comfort cushion stays as the initial gap error, so ego still eases off at once.
      shortfall = float(desired) - float(distance) - max(0.0, float(cushion))
      self.credit = max(0.0, shortfall) if fits else 0.0
      return self.credit
    self.credit = 0.0 if braking else max(0.0, self.credit - CUTIN_RECOVER_RATE * dt)
    return self.credit
