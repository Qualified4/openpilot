"""Hyundai CAN FD: zero aReq with StopReq, without automatic release/retry.

Thresholds below are experimental, not OEM acceptance conditions. This controller
cannot guarantee stopping; ECU response must be measured on the vehicle.
"""
from dataclasses import dataclass
from enum import StrEnum
import math


DT = 0.02  # SCC_CONTROL is transmitted at 50 Hz
ENTRY_SPEED = 0.18  # m/s; let aReqValue decelerate smoothly below IBS self-lock speed before StopReq=1
FALLBACK_ENTRY_SPEED = 0.70  # m/s; legacy entry threshold for progress-failure safety fallback
APPROACH_STALL_TIMEOUT = 1.5  # s; trigger fallback StopReq=1 if speed fails to progress below FALLBACK_ENTRY_SPEED
APPROACH_MAX_LOW_SPEED_TIME = 4.0  # s; hard upper bound in (ENTRY_SPEED, FALLBACK_ENTRY_SPEED]
APPROACH_PROGRESS_DELTA = 0.03  # m/s; speed drop required to reset the stall timer
STOP_SPEED = 0.05
MOVING_SPEED = 0.10
STOP_CONFIRM_TIME = 0.2
APPROACH_ACCEL = -0.30  # m/s^2; gentle flat approach floor (safe margin below -0.25 0x412 lamp-off, softer than -0.45)
GRAVITY = 9.81  # m/s^2
MAX_UPHILL_SLOPE_COMP = 0.80  # m/s^2 (~8.2% grade cap matching unified_long.py)
STOP_LOWER_BAND = 0.20  # fixed during active ACC, including before StopReq; never copied from stock
PRECHARGE_CLOSE_LEAD_DIST = 2.80  # m; close-lead safety distance reference


def uphill_gravity_comp(pitch_rad: float = 0.0) -> float:
  """Uphill gravity deceleration component g*sin(pitch) capped at MAX_UPHILL_SLOPE_COMP."""
  if not math.isfinite(pitch_rad) or pitch_rad <= 0.0:
    return 0.0
  return min(MAX_UPHILL_SLOPE_COMP, GRAVITY * math.sin(pitch_rad))


def approach_accel_floor(pitch_rad: float = 0.0) -> float:
  """Slope-compensated approach deceleration floor keeping uphill hydraulic braking <= APPROACH_ACCEL."""
  return APPROACH_ACCEL - uphill_gravity_comp(pitch_rad)


class StopPhase(StrEnum):
  idle = "idle"
  approach = "approach"
  request = "request"
  held = "held"


@dataclass(frozen=True)
class StopCommand:
  stop_req: int
  raw: float
  value: float
  lower: float


class CanfdStopping:
  def __init__(self):
    # Packet history survives episode resets; it follows the final StopReq,
    # including approach and interlock overrides.
    self.last_scc_stop_req = 0
    self.last_scc_jerk_upper = 1.0
    self.reset()

  def limit_scc_jerk_upper(self, stop_req: int, jerk_upper: float) -> float:
    """Separate an Upper increase from the first StopReq frame, not its onset."""
    if stop_req == 1 and self.last_scc_stop_req != 1:
      jerk_upper = min(jerk_upper, self.last_scc_jerk_upper)
    self.last_scc_stop_req = stop_req
    self.last_scc_jerk_upper = jerk_upper
    return jerk_upper

  def reset(self):
    self.stop_object_active = False
    self.phase = StopPhase.idle
    self.reason = "inactive"
    self.stopped_time = 0.0
    self.low_speed_approach_time = 0.0
    self.stall_time = 0.0
    self.stall_ref_speed = math.inf

  def enter(self, phase: StopPhase, reason: str):
    self.phase = phase
    self.reason = reason

  def update(self, *, active: bool, requested: bool, speed: float, held: bool,
             accel: float, previous_value: float, jerk_u: float, jerk_l: float,
             pitch_rad: float = 0.0, soft_hold: bool = False, close_lead: bool = False) -> StopCommand | None:
    # Caller validates sensor values and applies pedal/CAN/hold interlocks.
    if not active or not requested:
      self.reset()
      return None

    if self.phase == StopPhase.idle:
      if speed > ENTRY_SPEED:
        self.enter(StopPhase.approach, "stop_requested")
        if speed <= FALLBACK_ENTRY_SPEED:
          self.low_speed_approach_time = DT
          self.stall_time = DT
          self.stall_ref_speed = speed
      else:
        self.enter(StopPhase.request, "stop_requested")
    elif self.phase == StopPhase.approach:
      if speed <= ENTRY_SPEED:
        self.enter(StopPhase.request, "entry_speed")
      elif speed <= FALLBACK_ENTRY_SPEED:
        # Progress-failure safety fallback: if persistent creep or speed-channel
        # offset prevents reaching ENTRY_SPEED (0.18 m/s), fall back to the
        # proven FALLBACK_ENTRY_SPEED (0.70 m/s) StopReq=1 handover in finite time.
        self.low_speed_approach_time += DT
        if speed <= self.stall_ref_speed - APPROACH_PROGRESS_DELTA:
          self.stall_ref_speed = speed
          self.stall_time = 0.0
        else:
          if not math.isfinite(self.stall_ref_speed):
            self.stall_ref_speed = speed
          self.stall_time += DT
        if (self.stall_time >= APPROACH_STALL_TIMEOUT - 1e-9
            or self.low_speed_approach_time >= APPROACH_MAX_LOW_SPEED_TIME - 1e-9):
          self.enter(StopPhase.request, "approach_stall_fallback")
      else:
        self.low_speed_approach_time = 0.0
        self.stall_time = 0.0
        self.stall_ref_speed = math.inf

    self.stopped_time = self.stopped_time + DT if speed <= STOP_SPEED else 0.0
    stopped = (held and speed <= MOVING_SPEED) or self.stopped_time >= STOP_CONFIRM_TIME
    if stopped:
      if self.phase != StopPhase.held:
        self.enter(StopPhase.held, "stop_observed")
    elif self.phase == StopPhase.held:
      # Motion changes diagnostics only. Never release StopReq to retry, even
      # when speed rises above the initial entry threshold after a request.
      self.enter(StopPhase.request, "motion_after_hold")

    if self.phase in (StopPhase.request, StopPhase.held):
      # Match the observed Ioniq stock entry: both aReq fields become zero in
      # the FIRST StopReq frame, bypassing the ordinary aReqValue jerk ramp.
      return StopCommand(1, 0.0, 0.0, STOP_LOWER_BAND)

    # Preserve the existing approach deceleration (with uphill slope compensation) until low-speed entry.
    raw = min(accel, approach_accel_floor(pitch_rad))
    value = min(0.0, max(previous_value - jerk_l * DT, min(raw, previous_value + jerk_u * DT)))
    return StopCommand(0, raw, value, STOP_LOWER_BAND)
