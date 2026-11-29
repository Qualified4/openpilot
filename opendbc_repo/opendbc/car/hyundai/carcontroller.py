import math
import time
from collections import deque

import capnp
import numpy as np
from opendbc.car.hyundai.scalar import clip_float
from opendbc.can import CANPacker
from opendbc.car import Bus, CanData, DT_CTRL, apply_driver_steer_torque_limits, common_fault_avoidance, make_tester_present_msg, structs, apply_std_steer_angle_limits
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.hyundai import ccnc_lane_marking, hyundaicanfd, hyundaican
from opendbc.car.hyundai.carstate import CarState
from opendbc.car.hyundai.lane_crossing import LaneCrossing
from opendbc.car.hyundai.stopping import CanfdStopping, StopPhase, approach_accel_floor
from opendbc.car.hyundai.steering_handover import SteeringHandover
from opendbc.car.carlog import carlog
from opendbc.car.hyundai.hyundaicanfd import CanBus
from opendbc.car.hyundai.values import HyundaiFlags, Buttons, CarControllerParams, CAR, CAN_GEARS, HyundaiExtFlags
from opendbc.car.interfaces import CarControllerBase
from opendbc.car.vehicle_model import VehicleModel
from opendbc.car.hyundai.values import get_pedal_interceptor_params
from opendbc.car.pedal_interceptor import PedalInterceptor
from openpilot.common.filter_simple import MyMovingAverage

VisualAlert = structs.CarControl.HUDControl.VisualAlert
LongCtrlState = structs.CarControl.Actuators.LongControlState


from openpilot.common.params import Params

# EPS faults if you apply torque while the steering angle is above 90 degrees for more than 1 second
# All slightly below EPS thresholds to avoid fault
MAX_ANGLE = 85
MAX_ANGLE_FRAMES = 89
MAX_ANGLE_CONSECUTIVE_FRAMES = 2
DRIVER_TORQUE_FILTER_TAU = 0.12
PRE_OVERRIDE_PREDICTION_TIME = 0.15
PRE_OVERRIDE_START_RATIO = 0.90
PRE_OVERRIDE_FULL_RATIO = 1.05
PRE_OVERRIDE_RAW_MIN_RATIO = 0.70
PRE_OVERRIDE_FILTERED_MIN_RATIO = 0.65
PRE_OVERRIDE_MIN_RATE_RATIO = 0.50
PRE_OVERRIDE_CONFIRM_FRAMES = 2
PRE_OVERRIDE_MAX_TORQUE_DELTA = -10.0
# Hand-resting torque blips shorter than this must not stretch recovery_time.
OVERRIDE_COUNT_MIN_FRAMES = int(0.3 / DT_CTRL)
LOW_SPEED_ANGLE_RATE_RAMP_SPEED = 15.0 * CV.KPH_TO_MS
MID_SPEED_ANGLE_RATE_LIMIT_SPEED = 40.0 * CV.KPH_TO_MS
LARGE_ANGLE_UNWIND_RATE = 1.5  # deg/tick: allow a quicker return from the EPS fault-angle region
CANFD_JERK_UPPER_MIN = 1.0
CANFD_JERK_LIMIT_MAX = 5.0
# CanfdBlinkerKick: in D at any speed (user 10-27: city lane changes are slow) the parking ECU (APRK, 0x7B1) is silenced
# around a kick and SPAS2 BLINKER_CONTROL is sent in its place; out of D its default session returns
APRK_ADDR = 0x7B1
APRK_EXT_SESSION = bytes([0x02, 0x10, 0x03, 0, 0, 0, 0, 0])
APRK_COM_DISABLE = bytes([0x03, 0x28, 0x83, 0x01, 0, 0, 0, 0])
APRK_DEFAULT_SESSION = bytes([0x02, 0x10, 0x01, 0, 0, 0, 0, 0])
# Handoff like the owner's spas.Session: SPAS frames go out only after the ECU answered 10 03 (50 03) and its own SPAS1/
# SPAS2 stayed off ECAN for 0.1 s; they stop the moment a stock frame shows up again. 10-26..30 it never answered on
# bus 0 (0 of ~140) and every kick overwrote a live stock stream - 21 bus-offs and one CAN error at 112 km/h on 10-30
# (02_logs/measurements.md §36). The request now also goes to ACAN, where a second SPAS1 stream runs.
APRK_IDLE, APRK_ASK, APRK_WAIT_QUIET, APRK_ACTIVE, APRK_FAILED = range(5)
APRK_REPLY_FRAMES = int(0.4 / DT_CTRL)
APRK_QUIET_NANOS = 100_000_000
# kick: ~2 flashes when the driver starts crossing a lane line without the blinker (lane_crossing.py).
# shortcut: flash count at 1.0 s is not measured (BCM ran on ~1.2 s after the command stopped, EV4 10-26), tune after a drive
BLINKER_PULSE_FRAMES = int(1.0 / DT_CTRL)
# No kick across a yellow (centre) line. The camera color drops to 0 while the line is crossed (10-30 seg 22: 10 -> 2
# at the kick), so a yellow seen on that side in the last 2 s counts (10-30 seg 1: kick over yellow dashed 20)
YELLOW_HOLD_FRAMES = int(2.0 / DT_CTRL)
# CanfdBlinkerHoldChange/Wait: a kick lamp reads back as the driver's blinker for its 1 s pulse, ~1.2 s of body
# controller tail and 0.5 s of carState hold, so a hold DesireHelper asks for this soon after a kick is refused
HOLD_AFTER_KICK_FRAMES = int(3.0 / DT_CTRL)
# CanfdBvmView: SVM_STATUS_400 BVM_VIEW values that showed the blind-spot camera on the Ioniq 5 PE (left 1..3, right
# 4..6, settled 3 / 6), sent at the car's own 5 Hz
BVM_VIEW_BYTE = {1: 3, 2: 6}
BVM_SEND_FRAMES = int(0.2 / DT_CTRL)
OWN_BIT = {"left": 1, "right": 2}  # boundary_indicator.own() bits
HOLD_SIDE = {"left": 3, "right": 4}
# card runs these at 100 Hz (11-14: card used ~80% of its core). A CarState field the schema lacks raises inside pycapnp
# before getattr's default applies (~8 us per read on a PC): it is known absent from the schema instead.
_CAPNP_STRUCTS = (capnp.lib.capnp._DynamicStructBuilder, capnp.lib.capnp._DynamicStructReader)
_CAR_STATE_FIELDS = frozenset(structs.CarState.schema.fieldnames)
_lane_change_memo = (None, None)  # (modelV2 reader, _lane_change_meta of it)


def _out_flag(out, name):
  """getattr(CS.out, name, False), without the pycapnp exception for a field this fork's CarState does not have."""
  if isinstance(out, _CAPNP_STRUCTS) and name not in _CAR_STATE_FIELDS:
    return False
  return getattr(out, name, False)


def _lane_change_meta(md):
  """(laneChangeState, laneChangeDirection, laneChangeBlinkerHold, meta) of a modelV2 as strings; None without one.
  card hands the same immutable reader until the next modelV2 (20 Hz), so a reader's fields are read once."""
  global _lane_change_memo
  if md is None:
    return None
  if md is _lane_change_memo[0]:
    return _lane_change_memo[1]
  meta = md.meta
  fields = None if meta is None else (str(meta.laneChangeState), str(getattr(meta, "laneChangeDirection", "none")),
                                      str(getattr(meta, "laneChangeBlinkerHold", "none")), meta)
  if isinstance(md, capnp.lib.capnp._DynamicStructReader):
    _lane_change_memo = (md, fields)
  return fields
CANFD_JERK_ERROR_DELAY = 0.5
CANFD_JERK_ERROR_FILTER_TIME = 0.4
CANFD_JERK_ERROR_DEADBAND = 0.25
CANFD_JERK_ERROR_FULL_SCALE = 0.5
CANFD_JERK_RELEASE_THRESHOLD = 0.1
CANFD_PRECHARGE_JERK_LOWER = 1.2
CANFD_COMFORT_JERK_LOWER_GAIN = 2.0
CANFD_COMFORT_JERK_LOWER_MAX = 2.4
CANFD_HAZARD_ACCEL_THRESH = -2.5
CANFD_HAZARD_LEAD_ACCEL_THRESH = -2.5
CANFD_HAZARD_CLOSE_LEAD_ACCEL_THRESH = -1.8
CANFD_HAZARD_EGO_DECEL = 4.0
CANFD_HAZARD_LEAD_DECEL = 4.25
CANFD_HAZARD_REACTION = 0.6
CANFD_HAZARD_STOP_DIST = 3.5
CANFD_HAZARD_TTC_MAX = 3.5
CANFD_HAZARD_DEEP_DMIN_RATIO = 0.60
CANFD_HAZARD_STOPPED_LEAD_V = 1.0
# Some CAN-FD SCC implementations need a higher lower-jerk limit to follow sustained
# deceleration requests. Keep the historical MPC-jerk limit as the default and blend
# toward this stock-like feedforward only after measured under-deceleration.
CANFD_JERK_LOWER_ACCEL_BP = [0.0, 0.8, 1.2, 1.5, 2.0, 2.5, 3.2]
CANFD_JERK_LOWER_LIMIT_V = [1.2, 1.2, 1.2, 1.7, 3.0, 3.3, 3.7]

vibrate_intervals = [
  (0.0, 0.5),
  (1.0, 1.5),
  #(2.5, 3.0),
  #(3.5, 4.0),
  (5.0, 5.5),
  (6.0, 6.5),
  (7.5, 8.0),
]

def process_hud_alert(enabled, fingerprint, hud_control):
  sys_warning = (hud_control.visualAlert in (VisualAlert.steerRequired, VisualAlert.ldw))

  # initialize to no line visible
  # TODO: this is not accurate for all cars
  sys_state = 1
  if hud_control.leftLaneVisible and hud_control.rightLaneVisible or sys_warning:  # HUD alert only display when LKAS status is active
    sys_state = 3 if enabled or sys_warning else 4
  elif hud_control.leftLaneVisible:
    sys_state = 5
  elif hud_control.rightLaneVisible:
    sys_state = 6

  # initialize to no warnings
  left_lane_warning = 0
  right_lane_warning = 0
  if hud_control.leftLaneDepart:
    left_lane_warning = 1 if fingerprint in (CAR.GENESIS_G90, CAR.GENESIS_G80) else 2
  if hud_control.rightLaneDepart:
    right_lane_warning = 1 if fingerprint in (CAR.GENESIS_G90, CAR.GENESIS_G80) else 2

  return sys_warning, sys_state, left_lane_warning, right_lane_warning

def rate_limit(x, x_last, lo, hi):
  return clip_float(x, x_last + lo, x_last + hi)


def is_canfd_hazard_braking(accel: float, v_ego: float, radar_state=None, fcw: bool = False) -> bool:
  """Return True on frame 0 for genuine hazard braking so full 4.0x / 5.0 m/s^3 authority is preserved."""
  if fcw or accel <= CANFD_HAZARD_ACCEL_THRESH:
    return True
  lead = getattr(radar_state, "leadOne", None) if radar_state is not None else None
  if lead is None or not getattr(lead, "status", False):
    return False
  d_rel = float(getattr(lead, "dRel", math.inf))
  v_lead = float(getattr(lead, "vLead", math.inf))
  a_lead = float(getattr(lead, "aLeadK", 0.0))
  v_rel = float(getattr(lead, "vRel", v_lead - v_ego))
  if not (math.isfinite(d_rel) and math.isfinite(v_lead)):
    return False
  if math.isfinite(a_lead) and a_lead < CANFD_HAZARD_LEAD_ACCEL_THRESH:
    return True
  v_e = max(0.0, float(v_ego)) if math.isfinite(v_ego) else 0.0
  v_l = max(0.0, v_lead)
  d_min = (
    CANFD_HAZARD_REACTION * v_e
    + (v_e * v_e) / (2.0 * CANFD_HAZARD_EGO_DECEL)
    - (v_l * v_l) / (2.0 * CANFD_HAZARD_LEAD_DECEL)
    + CANFD_HAZARD_STOP_DIST
  )
  if d_rel <= d_min:
    ttc = d_rel / (-v_rel) if (math.isfinite(v_rel) and v_rel < -0.5) else math.inf
    if (v_l <= CANFD_HAZARD_STOPPED_LEAD_V
        or ttc <= CANFD_HAZARD_TTC_MAX
        or (math.isfinite(a_lead) and a_lead <= CANFD_HAZARD_CLOSE_LEAD_ACCEL_THRESH)
        or d_rel <= CANFD_HAZARD_DEEP_DMIN_RATIO * d_min):
      return True
  return False


def calculate_canfd_jerk_limits(accel: float, jerk: float, tracking_error: float = 0.0,
                                direct_jerk_upper: float | None = None,
                                direct_jerk_lower: float | None = None,
                                hazard: bool = False) -> tuple[float, float]:
  if direct_jerk_upper is not None:
    jerk_u = np.clip(direct_jerk_upper, CANFD_JERK_UPPER_MIN, CANFD_JERK_LIMIT_MAX)
  else:
    jerk_u = np.clip(jerk * 2.0, CANFD_JERK_UPPER_MIN, CANFD_JERK_LIMIT_MAX)
  if hazard or accel <= CANFD_HAZARD_ACCEL_THRESH:
    jerk_l_mpc = np.clip(-jerk * 4.0, 1.0, CANFD_JERK_LIMIT_MAX)
  else:
    jerk_l_mpc = np.clip(-jerk * CANFD_COMFORT_JERK_LOWER_GAIN, 1.0, CANFD_COMFORT_JERK_LOWER_MAX)

  # A clearly positive jerk means the plan is releasing deceleration. In that case, or when
  # the vehicle is already tracking the request, return to the historical jerk-based
  # limit immediately instead of allowing acceleration demand alone to hold braking.
  assist_ratio = 0.0
  if jerk <= CANFD_JERK_RELEASE_THRESHOLD:
    assist_ratio = np.clip((tracking_error - CANFD_JERK_ERROR_DEADBAND) / CANFD_JERK_ERROR_FULL_SCALE, 0.0, 1.0)

  decel_request = max(0.0, -accel)
  jerk_l_feedforward = np.interp(decel_request, CANFD_JERK_LOWER_ACCEL_BP, CANFD_JERK_LOWER_LIMIT_V)
  jerk_l_assist = 1.0 + assist_ratio * (jerk_l_feedforward - 1.0)
  jerk_l = max(jerk_l_mpc, jerk_l_assist)
  if direct_jerk_lower is not None:
    jerk_l = max(jerk_l, direct_jerk_lower)
  jerk_l = np.clip(jerk_l, 1.0, CANFD_JERK_LIMIT_MAX)
  return float(jerk_u), float(jerk_l)

def apply_steer_angle_limits_physics(desired_sw_deg: float,
                                     last_sw_deg: float,
                                     v_ego: float,
                                     steering_sw_deg: float,
                                     lat_active: bool,
                                     wheelbase_m: float,
                                     steer_ratio: float,
                                     steer_sw_max_deg: float,
                                     model_v2=None) -> float:
  max_lat_accel = 8.5   # m/s^2
  max_lat_jerk  = 4.0   # m/s^3
  y_std_1s = 0.1
  if model_v2 is not None and len(model_v2.position.yStd) > 10:
    model_y_std_1s = float(model_v2.position.yStd[10])
    if np.isfinite(model_y_std_1s) and model_y_std_1s >= 0.0:
      y_std_1s = model_y_std_1s
  max_sw_rate_deg_per_tick = float(np.interp(y_std_1s, [0.1, 0.2, 0.4], [2.0, 1.5, 0.8]))
  v = max(float(v_ego), 1.0)

  target_sw = clip_float(desired_sw_deg, -steer_sw_max_deg, steer_sw_max_deg)
  if v_ego < MID_SPEED_ANGLE_RATE_LIMIT_SPEED:
    # Keep low/mid-speed angle commands quieter without reducing LKAS_ANGLE_MAX_TORQUE.
    # Allow the angle, but slow the arrival: 0~15 kph ramps 0.8->1.1 deg/tick,
    # then 15~40 kph tapers 1.1->0.8 deg/tick. Above 40 kph, physics limits take over.
    low_mid_speed_cap = float(np.interp(v_ego,
                                        [0.0, LOW_SPEED_ANGLE_RATE_RAMP_SPEED, MID_SPEED_ANGLE_RATE_LIMIT_SPEED],
                                        [0.8, 1.1, 0.8]))
    max_sw_rate_deg_per_tick = min(max_sw_rate_deg_per_tick, low_mid_speed_cap)

  target_rw = target_sw / steer_ratio
  last_rw   = float(last_sw_deg) / steer_ratio

  # --- accel limit ---
  rw_max_rad = np.arctan((max_lat_accel * wheelbase_m) / (v * v))
  rw_max = float(np.degrees(rw_max_rad))

  # --- jerk -> rate limit ---
  sec2 = 1.2
  max_drw_dt = (max_lat_jerk * wheelbase_m) / (v * v * sec2)     # rad/s
  max_drw_per_tick = max_drw_dt * DT_CTRL                        # rad/tick
  max_drw_per_tick_deg = float(np.degrees(max_drw_per_tick))

  err = abs(target_sw - last_sw_deg)
  if err > 20.0:
    max_sw_rate_deg_per_tick = min(max_sw_rate_deg_per_tick, 1.0)

  # Once steering is in the large-angle region, do not make the return toward center wait on
  # the normal low-speed/large-error cap. This only relaxes unwinding; winding farther into the
  # turn keeps all existing limits.
  unwinding_large_angle = abs(last_sw_deg) >= MAX_ANGLE and last_sw_deg * (target_sw - last_sw_deg) < 0.0
  if unwinding_large_angle:
    max_sw_rate_deg_per_tick = max(max_sw_rate_deg_per_tick, LARGE_ANGLE_UNWIND_RATE)

  max_drw_per_tick_deg = min(
    max_drw_per_tick_deg,
    max_sw_rate_deg_per_tick / steer_ratio
  )

  # --- rate limit ---
  cmd_rw = rate_limit(target_rw, last_rw, -max_drw_per_tick_deg, max_drw_per_tick_deg)

  # --- accel clip ---
  cmd_rw = clip_float(cmd_rw, -rw_max, rw_max)

  if not lat_active:
    cmd_rw = float(steering_sw_deg) / steer_ratio

  cmd_sw = cmd_rw * steer_ratio
  return clip_float(cmd_sw, -steer_sw_max_deg, steer_sw_max_deg)

class CarController(CarControllerBase):
  def __init__(self, dbc_names, CP):
    super().__init__(dbc_names, CP)
    self.CAN = CanBus(CP)
    self.params = CarControllerParams(CP)
    self.packer = CANPacker(dbc_names[Bus.pt])
    self.angle_limit_counter = 0

    self.accel_last = 0
    self.accel_value_last = 0.0
    self.display_lead_lateral = hyundaicanfd.DisplayLeadLateralFilter()
    self.canfd_stopping = (CanfdStopping()
                           if CP.flags & HyundaiFlags.CANFD and CP.openpilotLongitudinalControl else None)
    self.apply_torque_last = 0
    self.car_fingerprint = CP.carFingerprint
    pedal_interceptor_params = get_pedal_interceptor_params(CP)
    self.pedal_interceptor = (PedalInterceptor(CANPacker(dbc_names[Bus.party]), pedal_interceptor_params)
                              if pedal_interceptor_params is not None else None)
    self.last_button_frame = 0

    self.hyundai_jerk = HyundaiJerk()
    self.speedCameraHapticEndFrame = 0
    self.hapticFeedbackWhenSpeedCamera = 0
    self.max_angle_frames = MAX_ANGLE_FRAMES
    self.blinking_signal = False # 1Hz
    self.blinking_frame = int(1.0 / DT_CTRL)
    self.soft_hold_mode = 2
    self.blinker_control = False  # CanfdBlinkerKick
    self.blinker_kick_mode = 1  # CanfdBlinkerKickMode: 0 only after an ack, 1 panda piggyback, 2 direct 25 Hz, 3 direct 100 Hz
    self.blinker_kick_model = False  # CanfdBlinkerKickModel: also kick on a model lane change start (kick_pulse)
    self.blinker_test = 0  # CanfdBlinkerMenuTest: 1 left, 2 right (menu test, any speed/gear)
    self.blinker_hold_change = False  # CanfdBlinkerHoldChange: keep the driver's lane change lamp lit until it is done
    self.blinker_hold_wait = False  # CanfdBlinkerHoldWait: keep it lit while that change waits
    self.hold_refused = False  # the current hold request came right after a kick: that lamp may be ours, not held
    self.bvm_view = 0  # CanfdBvmView: 1 left, 2 right blind-spot camera on the cluster, no blinker (display only)
    self.aprk_buses = ()
    self.aprk_state, self.aprk_frame, self.aprk_nanos, self.aprk_acked = APRK_IDLE, 0, 0, False
    self.lane_crossing, self.blinker_side, self.blinker_pulse_end = LaneCrossing(), 0, 0
    self.lane_change_prev, self.model_pulse = "off", False  # last modelV2 laneChangeState; pulse from the model trigger
    self.yellow_until = [0, 0]  # left, right
    # set by card's KickOutput (carrot-wip's common indicator policy) only on its KICK_CARS harness; this path does not
    # read them: CanfdBlinkerKick here follows kick_pulse / hold_side (Sonata 2024 and others), as on joongyu01
    self.kick_output_ready = False
    self.kick_direction = 0
    self.kick_request_id = None

    self.activateCruise = 0
    self.button_wait = 12
    self.cruise_buttons_msg_values = None
    self.cruise_buttons_msg_cnt = 0
    self.button_spamming_count = 0
    self.prev_clu_speed = 0
    self.button_spam1 = 8
    self.button_spam2 = 30
    self.button_spam3 = 1

    self.apply_angle_last = 0
    self.steering_template_ready = False
    self.lkas_max_torque = 0
    self.angle_max_torque = 250
    self.steering_pressed_prev = False
    self.recovering_from_override = False
    self.full_recovery_frames = 0
    self.repeated_override_count = 0
    self.steering_pressed_frames = 0
    self.override_latched = False
    self.override_release_frames = 0
    self.driver_torque_filtered = 0.0
    self.driver_torque_filtered_prev = 0.0
    self.pre_override_frames = 0

    self.steer_handover = SteeringHandover()
    self.handover_model_frame = None
    self.handover_model_time = 0

    self.lkas11_active = False

    self.canfd_debug = 0
    self.MainMode_ACC_trigger = 0
    self.LFA_trigger = 0

    self.activeCarrot = 0
    self.camera_scc_params = Params().get_int("HyundaiCameraSCC")
    self.is_ldws_car = Params().get_bool("IsLdwsCar")
    self.enable_corner_radar = 0
    self.paddle_mode = Params().get_int("PaddleMode")

    self.steerDeltaUpOrg = self.steerDeltaUp = self.steerDeltaUpLC = self.params.STEER_DELTA_UP
    self.steerDeltaDownOrg = self.steerDeltaDown = self.steerDeltaDownLC = self.params.STEER_DELTA_DOWN

  def kick_pulse(self, CS):
    """CanfdBlinkerKick trigger, any CAN: starts a BLINKER_PULSE_FRAMES pulse toward blinker_side (3 left, 4 right) with
    the lamp off, in D, outside a tunnel / roundabout. True while a pulse runs.
    - the driver crossing a lane line (lane_crossing), not across a yellow line and not during a model lane change:
      nothing owns that lamp, so it must not light up a change DesireHelper is running.
    - CanfdBlinkerKickModel: modelV2 laneChangeState rising to laneChangeStarting (remote, app, voice, navigation), only
      when that side's indicatorIsolationMask bit rides in the same modelV2: DesireHelper owned the lamp on that frame, so
      the kicked lamp cannot read back as the driver's blinker (EV4 10-26: a lamp held through the change never went off,
      measurements 31: a kick lamp started a change). Not in a cruise CANCEL latch; cut when the change is cancelled."""
    drive = CS.out.gearShifter == structs.CarState.GearShifter.drive
    lamp = CS.out.leftBlinker or CS.out.rightBlinker
    # lane changes are banned in a tunnel announced as no-lane-change, and for 20 s after a roundabout sign. CarState has
    # naviTunnel / naviRoundabout (car.capnp) but nothing on this branch sets them yet: both read False.
    tunnel = _out_flag(CS.out, "naviTunnel") or _out_flag(CS.out, "naviRoundabout")
    md = getattr(CS, "modelV2", None)
    lane_change = _lane_change_meta(md)
    state = lane_change[0] if lane_change is not None else None  # None: no fresh modelV2, not a transition
    changing = state in ("laneChangeStarting", "laneChangeFinishing")
    side = self.lane_crossing.update(md, self.frame * DT_CTRL,
                                     self.blinker_control and drive and not lamp and not tunnel and not changing,
                                     CS.out.steeringTorque, torque_min=self.params.STEER_THRESHOLD)  # 250 CAN-FD, 150 classic
    # CCNC lane marking (card's latest parsed customReservedRawData2): its fresh colour head, with the CCNC display's own
    # expiry (ccnc_lane_marking.heads). Sonata 2024 has no stock 0x2A4/0x362, so its camera color is always 0.
    marking = getattr(CS, "ccnc_lane_marking", None)
    marking_now = time.monotonic_ns() if marking else 0
    for i, (name, line) in enumerate((("left", getattr(CS.out, "leftLaneLine", 0)), ("right", getattr(CS.out, "rightLaneLine", 0)))):
      # camera color: 0 none, 1 white, 2 yellow, 3 blue; or a fresh CCNC yellow (solid or dashed)
      if line // 10 == 2 or ccnc_lane_marking.heads(marking, name, marking_now)[1] == "yellow":
        self.yellow_until[i] = self.frame + YELLOW_HOLD_FRAMES
    if side and self.frame < self.yellow_until[side - 3]:
      side = 0
    model = False
    if state is not None:
      bit = OWN_BIT.get(lane_change[1], 0)
      # no yellow-line guard: the model FSM already decided to change lanes there
      model = (state == "laneChangeStarting" and self.lane_change_prev != state and bit and self.blinker_control and
               self.blinker_kick_model and drive and not lamp and not tunnel and
               not getattr(CS.out, "cruiseCancelState", False) and bool(lane_change[3].indicatorIsolationMask & bit))
      self.lane_change_prev = state
      if model:
        side = bit + 2
      elif state == "off" and self.model_pulse and self.frame < self.blinker_pulse_end:
        self.blinker_pulse_end = self.frame  # the change was cancelled: so is its lamp
    if side:
      self.blinker_side, self.blinker_pulse_end, self.model_pulse = side, self.frame + BLINKER_PULSE_FRAMES, model
    return self.frame < self.blinker_pulse_end

  def hold_side(self, CS):
    """CanfdBlinkerHoldChange / CanfdBlinkerHoldWait: 3 (left), 4 (right) or 0.

    DesireHelper decides (desire_lib/blinker_hold.py) and sends the side in modelV2.meta.laneChangeBlinkerHold: only for
    the driver's own request, released once the car is 70 % into the new lane, as laneChangeFinishing starts or at its time
    caps (whichever comes first), and it masks the lamp tail itself.
    Here it is followed only in the phase its setting covers (Wait: preLaneChange, Change: Starting/Finishing), in D,
    without hazard lamps, and not right after a kick (that lamp may be ours: refused until the request clears)."""
    if not (self.blinker_hold_change or self.blinker_hold_wait):
      self.hold_refused = False
      return 0
    lane_change = _lane_change_meta(getattr(CS, "modelV2", None))
    if lane_change is None:
      return 0
    state = lane_change[0]
    side = HOLD_SIDE.get(lane_change[2], 0)
    if not side:
      self.hold_refused = False
      return 0
    if 0 < self.blinker_pulse_end and self.frame < self.blinker_pulse_end + HOLD_AFTER_KICK_FRAMES:
      self.hold_refused = True
    phase = ((self.blinker_hold_wait and state == "preLaneChange") or
             (self.blinker_hold_change and state in ("laneChangeStarting", "laneChangeFinishing")))
    drive = CS.out.gearShifter == structs.CarState.GearShifter.drive
    hazard = CS.out.leftBlinker and CS.out.rightBlinker
    return side if phase and drive and not hazard and not self.hold_refused else 0

  def bvm_view_msg(self, CS):
    """CanfdBvmView: the latest stock SVM_STATUS_400 (0x400, bus 0, 5 Hz) with only BVM_VIEW (byte 4) changed, so the
    cluster shows a blind-spot camera without the blinker. Copied, not zero-filled: byte 3 is 0x70 on the Sonata 2024
    (11-12 logs, 0 on the Ioniq 5 PE). Nothing before a stock frame was seen, or for a stock shape panda would refuse.
    Sent at 5 Hz; panda sends it right behind the next stock frame (never faster than the car). Display only."""
    stock = getattr(CS, "svm_status_400", None)
    view = BVM_VIEW_BYTE.get(self.bvm_view)
    if view is None or stock is None or len(stock) != 8 or self.frame % BVM_SEND_FRAMES:
      return []
    if stock[3] not in (0, 0x70) or any(stock[i] for i in (0, 1, 2, 5, 6, 7)):
      return []
    dat = bytearray(stock)
    dat[4] = view
    return [CanData(0x400, bytes(dat), self.CAN.ECAN)]

  def aprk_blinkers(self, CC, CS):
    ret = []
    drive = CS.out.gearShifter == structs.CarState.GearShifter.drive
    pulse = self.kick_pulse(CS)
    hold = self.hold_side(CS)
    # the parking ECU is paused only around a kick or a hold and restored right after it (menu test: any speed or gear).
    # APRK is asked on both buses - bus 0 ignored it 10-26, and a second SPAS1 stream with its own counter runs on bus 1
    want = self.blinker_test in (1, 2) or (self.blinker_control and drive and pulse) or bool(hold)
    now, stock, ack = getattr(CS, "can_nanos", 0), getattr(CS, "aprk_stock_nanos", 0), getattr(CS, "aprk_ack_nanos", 0)

    def give_back():
      restore = [CanData(APRK_ADDR, APRK_DEFAULT_SESSION, bus) for bus in self.aprk_buses]
      self.aprk_state, self.aprk_buses = (APRK_FAILED if want else APRK_IDLE), ()
      return ret + restore

    if not want:
      ret = give_back()
    elif self.aprk_state == APRK_IDLE:
      self.aprk_buses = (self.CAN.ECAN, self.CAN.ACAN)
      ret += [CanData(APRK_ADDR, APRK_EXT_SESSION, bus) for bus in self.aprk_buses]
      self.aprk_state, self.aprk_frame, self.aprk_nanos = APRK_ASK, self.frame, now
    elif self.aprk_state == APRK_ASK:
      if ack >= self.aprk_nanos and ack > 0:
        ret += [CanData(APRK_ADDR, APRK_COM_DISABLE, bus) for bus in self.aprk_buses]
        self.aprk_state, self.aprk_frame = APRK_WAIT_QUIET, self.frame
      elif self.frame - self.aprk_frame >= APRK_REPLY_FRAMES:
        if self.blinker_kick_mode == 0:
          return give_back()  # mode 0 blinks only after an ack
        # No answer (this car: 0 of ~180 requests, 10-24..11-05): the stock stream stays on the bus. Mode 1: panda holds
        # each of our SPAS frames and sends it right behind the stock one (hyundai_canfd_rx_tx_hook), so the same id
        # never starts twice at once - 10-30..11-02 that collision made error frames in 78/111 kicks and bus-off in 33.
        # Modes 2/3 (CANFD_SPAS_DIRECT): frames are queued as they come, at 25 Hz / 100 Hz - fewer / the old collisions.
        self.aprk_state, self.aprk_frame, self.aprk_nanos, self.aprk_acked = APRK_ACTIVE, self.frame, now, False
        if pulse and self.blinker_test not in (1, 2):
          self.blinker_pulse_end = self.frame + BLINKER_PULSE_FRAMES
    elif self.aprk_state == APRK_WAIT_QUIET:
      if self.frame - self.aprk_frame >= APRK_QUIET_NANOS // 10_000_000 and now - stock >= APRK_QUIET_NANOS:
        self.aprk_state, self.aprk_frame, self.aprk_nanos, self.aprk_acked = APRK_ACTIVE, self.frame, now, True
        if pulse and self.blinker_test not in (1, 2):
          self.blinker_pulse_end = self.frame + BLINKER_PULSE_FRAMES  # the handshake ate part of the pulse
      elif self.frame - self.aprk_frame >= APRK_REPLY_FRAMES:
        return give_back()
    elif self.aprk_state == APRK_ACTIVE:
      if self.aprk_acked and stock > self.aprk_nanos:
        return give_back()  # the ECU came back: stop before our frames collide with its own
      if self.frame % 100 == 0:
        ret += [make_tester_present_msg(APRK_ADDR, bus, suppress_response=True) for bus in self.aprk_buses]
      # every frame (100 Hz), twice APRK's 50 Hz: 10-26 APRK stayed on, so its BLINKER_CONTROL 0 frames interleave with ours
      if not self.aprk_acked and self.blinker_kick_mode == 2 and self.frame % 4:
        return ret  # direct 25 Hz: a quarter of the frames, a quarter of the collision chances
      left = (pulse and self.blinker_side == 3) or self.blinker_test == 1 or hold == 3
      right = (pulse and self.blinker_side == 4) or self.blinker_test == 2 or hold == 4
      ret.extend(hyundaicanfd.create_spas_messages(self.packer, self.CAN, self.frame, left, right, getattr(CS, "spas2", None)))
    return ret

  def update(self, CC, CS, now_nanos):

    if not self.steering_template_ready and self.CP.flags & HyundaiFlags.CANFD and self.CP.flags & HyundaiFlags.CAMERA_SCC:
      template = CS.lfa_alt if self.CP.flags & HyundaiFlags.ANGLE_CONTROL else CS.lfa
      self.steering_template_ready = template is not None
      if not self.steering_template_ready and CC.latActive:
        # Do not run an invisible steering ramp while camera TX discovery is
        # pending. Inactive handling below tracks the wheel and clears torque
        # and handover history, so the first emitted command starts bounded.
        CC = CC.as_builder()
        CC.latActive = False
        CC = CC.as_reader()

    if self.frame % 50 == 0:
      params = Params()
      self.max_angle_frames = params.get_int("MaxAngleFrames")
      steerMax = params.get_int("CustomSteerMax")
      steerDeltaUp = params.get_int("CustomSteerDeltaUp")
      steerDeltaDown = params.get_int("CustomSteerDeltaDown")
      steerDeltaUpLC = params.get_int("CustomSteerDeltaUpLC")
      steerDeltaDownLC = params.get_int("CustomSteerDeltaDownLC")
      if steerMax > 0:
        self.params.STEER_MAX = steerMax
      if steerDeltaUp > 0:
        self.steerDeltaUp = steerDeltaUp
        #self.params.ANGLE_TORQUE_UP_RATE = steerDeltaUp
      else:
        self.steerDeltaUp = self.steerDeltaUpOrg
      if steerDeltaDown > 0:
        self.steerDeltaDown = steerDeltaDown
        #self.params.ANGLE_TORQUE_DOWN_RATE = steerDeltaDown
      else:
        self.steerDeltaDown = self.steerDeltaDownOrg

      if steerDeltaUpLC > 0:
        self.steerDeltaUpLC = steerDeltaUpLC
      else:
        self.steerDeltaUpLC = self.steerDeltaUp
      if steerDeltaDownLC > 0:
        self.steerDeltaDownLC = steerDeltaDownLC
      else:
        self.steerDeltaDownLC = self.steerDeltaDown

      self.soft_hold_mode = 1 if params.get_int("AutoCruiseControl") > 1 else 2
      self.blinker_control = params.get_bool("CanfdBlinkerKick")
      self.blinker_kick_mode = params.get_int("CanfdBlinkerKickMode")
      self.blinker_kick_model = params.get_bool("CanfdBlinkerKickModel")
      self.blinker_test = params.get_int("CanfdBlinkerMenuTest")
      self.blinker_hold_change = params.get_bool("CanfdBlinkerHoldChange")
      self.blinker_hold_wait = params.get_bool("CanfdBlinkerHoldWait")
      self.bvm_view = params.get_int("CanfdBvmView")
      self.hapticFeedbackWhenSpeedCamera = int(params.get_int("HapticFeedbackWhenSpeedCamera"))

      self.button_spam1 = params.get_int("CruiseButtonTest1")
      self.button_spam2 = params.get_int("CruiseButtonTest2")
      self.button_spam3 = params.get_int("CruiseButtonTest3")
      self.speed_from_pcm = params.get_int("SpeedFromPCM")

      self.canfd_debug = params.get_int("CanfdDebug")
      self.camera_scc_params = params.get_int("HyundaiCameraSCC")
      self.enable_corner_radar = params.get_int("EnableCornerRadar")
      self.paddle_mode = params.get_int("PaddleMode")

    actuators = CC.actuators
    hud_control = CC.hudControl

    if hud_control.modelDesire in [3,4]:
      self.params.STEER_DELTA_UP = self.steerDeltaUpLC
      self.params.STEER_DELTA_DOWN = self.steerDeltaDownLC
    else:
      self.params.STEER_DELTA_UP = self.steerDeltaUp
      self.params.STEER_DELTA_DOWN = self.steerDeltaDown

    angle_control = self.CP.flags & HyundaiFlags.ANGLE_CONTROL

    # steering torque
    new_torque = int(round(actuators.torque * self.params.STEER_MAX))
    apply_torque = apply_driver_steer_torque_limits(new_torque, self.apply_torque_last, CS.out.steeringTorque, self.params)

    # >90 degree steering fault prevention
    self.angle_limit_counter, apply_steer_req = common_fault_avoidance(abs(CS.out.steeringAngleDeg) >= MAX_ANGLE, CC.latActive,
                                                                       self.angle_limit_counter, self.max_angle_frames,
                                                                       MAX_ANGLE_CONSECUTIVE_FRAMES)

    #apply_angle = apply_std_steer_angle_limits(actuators.steeringAngleDeg, self.apply_angle_last, CS.out.vEgoRaw,
    #                                           CS.out.steeringAngleDeg, CC.latActive, self.params.ANGLE_LIMITS)

    apply_angle = apply_steer_angle_limits_physics(
      actuators.steeringAngleDeg,
      self.apply_angle_last,
      CS.out.vEgoRaw,
      CS.out.steeringAngleDeg,
      CC.latActive,
      self.CP.wheelbase,
      self.CP.steerRatio,
      self.params.ANGLE_LIMITS.STEER_ANGLE_MAX,
      CS.modelV2,
    )


    if angle_control:
      apply_steer_req = CC.latActive

    angle_torque_cap = self.angle_max_torque

    steering_pressed_rising = CS.out.steeringPressed and not self.steering_pressed_prev
    if steering_pressed_rising:
      self.recovering_from_override = True
    self.steering_pressed_frames = self.steering_pressed_frames + 1 if CS.out.steeringPressed and CC.latActive else 0
    if self.steering_pressed_frames == OVERRIDE_COUNT_MIN_FRAMES:
      if 0 < self.full_recovery_frames < int(5.0 / DT_CTRL):
        self.repeated_override_count = min(self.repeated_override_count + 1, 3)
      self.full_recovery_frames = 0

    torque_threshold = max(self.params.STEER_THRESHOLD, 1.0)
    # Filter signed torque so alternating sensor noise cancels out before its
    # magnitude is used for pre-override prediction.
    driver_torque = float(CS.out.steeringTorque)
    driver_torque_abs = abs(driver_torque)
    if not CC.latActive:
      self.driver_torque_filtered = driver_torque
      self.driver_torque_filtered_prev = driver_torque
      self.pre_override_frames = 0
    else:
      torque_filter_alpha = DT_CTRL / (DRIVER_TORQUE_FILTER_TAU + DT_CTRL)
      self.driver_torque_filtered_prev = self.driver_torque_filtered
      self.driver_torque_filtered += torque_filter_alpha * (driver_torque - self.driver_torque_filtered)

    driver_torque_filtered_abs = abs(self.driver_torque_filtered)
    driver_torque_filtered_prev_abs = abs(self.driver_torque_filtered_prev)
    driver_torque_rate = max(0.0, (driver_torque_filtered_abs - driver_torque_filtered_prev_abs) / DT_CTRL)
    torque_ratio = driver_torque_filtered_abs / torque_threshold
    raw_torque_ratio = driver_torque_abs / torque_threshold
    predicted_torque_ratio = (
      driver_torque_filtered_abs + driver_torque_rate * PRE_OVERRIDE_PREDICTION_TIME
    ) / torque_threshold
    pre_override_candidate = (
      CC.latActive and
      not CS.out.steeringPressed and
      raw_torque_ratio > PRE_OVERRIDE_RAW_MIN_RATIO and
      torque_ratio > PRE_OVERRIDE_FILTERED_MIN_RATIO and
      predicted_torque_ratio > PRE_OVERRIDE_START_RATIO and
      driver_torque_rate > torque_threshold * PRE_OVERRIDE_MIN_RATE_RATIO
    )
    self.pre_override_frames = self.pre_override_frames + 1 if pre_override_candidate else 0
    pre_override_yield = 0.0
    if self.pre_override_frames >= PRE_OVERRIDE_CONFIRM_FRAMES:
      pre_override_yield = float(np.interp(
        predicted_torque_ratio,
        [PRE_OVERRIDE_START_RATIO, PRE_OVERRIDE_FULL_RATIO],
        [0.0, 1.0],
      ))
    recovery_allowed = False

    if CS.out.steeringPressed:
      # Start yielding immediately when driver override is confirmed.
      self.override_latched = True
      self.override_release_frames = 0
      torque_delta = -20.0
    elif pre_override_yield > 0.0:
      # Start handing off gently before steeringPressed flips to avoid a sharp torque drop.
      torque_delta = PRE_OVERRIDE_MAX_TORQUE_DELTA * pre_override_yield
    elif self.lkas_max_torque >= self.angle_max_torque:
      # Once fully recovered, hold full authority until the next driver override.
      torque_delta = 0.0
    elif self.override_latched:
      # Hold reduced authority until driver torque stays below 60% for 0.2 seconds.
      self.override_release_frames = self.override_release_frames + 1 if torque_ratio < 0.6 else 0
      if self.override_release_frames >= int(0.2 / DT_CTRL):
        self.override_latched = False
        self.override_release_frames = 0
        recovery_allowed = True
      else:
        torque_delta = 0.0
    else:
      recovery_allowed = True

    if recovery_allowed:
      # Use one-second model uncertainty to set the base torque recovery time.
      # Missing or invalid model data falls back to a moderate 1.5-second recovery.
      y_std_1s = 0.2
      if CS.modelV2 is not None and len(CS.modelV2.position.yStd) > 10:
        model_y_std_1s = float(CS.modelV2.position.yStd[10])
        if np.isfinite(model_y_std_1s) and model_y_std_1s >= 0.0:
          y_std_1s = model_y_std_1s

      recovery_time = float(np.interp(y_std_1s, [0.1, 0.2, 0.3, 0.4], [0.5, 0.8, 1.5, 3.0]))
      recovery_time = max(recovery_time, float(np.interp(
        self.repeated_override_count,
        [0, 1, 2, 3],
        [0.1, 1.0, 2.0, 3.0],
      )))
      base_rate_up = (self.angle_max_torque - self.params.ANGLE_MIN_TORQUE) * DT_CTRL / recovery_time

      # During recovery, taper the rate to zero. Only steeringPressed can reduce authority.
      torque_delta = base_rate_up * float(np.interp(torque_ratio, [0.6, 0.8], [1.0, 0.0]))
    self.lkas_max_torque = clip_float(self.lkas_max_torque + torque_delta, self.params.ANGLE_MIN_TORQUE, angle_torque_cap)

    if not CS.out.steeringPressed and self.recovering_from_override and self.lkas_max_torque >= self.angle_max_torque:
      self.recovering_from_override = False
      self.full_recovery_frames = 1
    elif not CS.out.steeringPressed and self.full_recovery_frames > 0:
      self.full_recovery_frames += 1
      if self.full_recovery_frames >= int(5.0 / DT_CTRL):
        self.full_recovery_frames = 0
        self.repeated_override_count = 0

    if not CC.latActive:
      apply_torque = 0
      self.lkas_max_torque = 0
      self.recovering_from_override = False
      self.full_recovery_frames = 0
      self.repeated_override_count = 0
      self.override_latched = False
      self.override_release_frames = 0
      self.driver_torque_filtered = 0.0
      self.driver_torque_filtered_prev = 0.0
      self.pre_override_frames = 0

    self.steering_pressed_prev = CS.out.steeringPressed if CC.latActive else False

    # Keep legacy history independent, but let an active handover select total
    # authority. A legacy max() would bypass its error-dependent recovery rate.
    steering_authority = self.lkas_max_torque
    if angle_control:
      model = CS.modelV2
      if model is not None and model.frameId != self.handover_model_frame:
        self.handover_model_frame = model.frameId
        self.handover_model_time = now_nanos
      model_valid = (model is not None and 0 <= now_nanos - self.handover_model_time <= 150_000_000 and
                     len(model.position.yStd) > 10 and np.isfinite(model.position.yStd[10]) and
                     0 <= model.position.yStd[10] <= 0.3)
      previous_handover_state = self.steer_handover.state
      steering_authority = self.steer_handover.update(
        # Combined convergence/release recovery is standard for angle control.
        mode=3, now=now_nanos * 1e-9, baseline=self.lkas_max_torque,
        minimum=self.params.ANGLE_MIN_TORQUE, maximum=self.angle_max_torque,
        driver=driver_torque, threshold=torque_threshold, pressed=CS.out.steeringPressed,
        target_error=actuators.steeringAngleDeg - CS.out.steeringAngleDeg,
        command_error=apply_angle - CS.out.steeringAngleDeg, speed=CS.out.vEgoRaw,
        wheelbase=self.CP.wheelbase, steer_ratio=self.CP.steerRatio, active=CC.latActive,
        valid=bool(CS.out.canValid and not CS.out.steerFaultTemporary and not CS.out.steerFaultPermanent and model_valid),
      )
      if self.frame % 100 == 0 or previous_handover_state != self.steer_handover.state:
        carlog.info("SteeringHandover mode=3 state=%s effort=%.3f error=%.3f legacy=%.1f cap=%.1f",
                    self.steer_handover.state, self.steer_handover.effort or 0.0,
                    self.steer_handover.error, self.lkas_max_torque, steering_authority)

    self.apply_angle_last = apply_angle

    # Hold torque with induced temporary fault when cutting the actuation bit
    torque_fault = CC.latActive and not apply_steer_req

    self.apply_torque_last = apply_torque

    # accel + longitudinal
    accel = clip_float(actuators.accel, CarControllerParams.ACCEL_MIN, CarControllerParams.ACCEL_MAX)
    stopping = actuators.longControlState == LongCtrlState.stopping
    set_speed_in_units = hud_control.setSpeed * (CV.MS_TO_KPH if CS.is_metric else CV.MS_TO_MPH)

    # HUD messages
    sys_warning, sys_state, left_lane_warning, right_lane_warning = process_hud_alert(CC.enabled, self.car_fingerprint,
                                                                                      hud_control)

    active_speed_decel = hud_control.activeCarrot == 3 and self.activeCarrot != 3 # 3: Speed Decel
    self.activeCarrot = hud_control.activeCarrot
    if active_speed_decel and self.speedCameraHapticEndFrame < 0: # 과속카메라 감속시작
      self.speedCameraHapticEndFrame = self.frame + (8.0 / DT_CTRL)  #8초간 켜줌.
    elif not active_speed_decel:
      self.speedCameraHapticEndFrame = -1

    if 0 <= self.speedCameraHapticEndFrame - self.frame < int(8.0 / DT_CTRL) and self.hapticFeedbackWhenSpeedCamera > 0:
      t = (self.frame - (self.speedCameraHapticEndFrame - int(8.0 / DT_CTRL))) * DT_CTRL

      for start, end in vibrate_intervals:
        if start <= t < end:
          left_lane_warning = right_lane_warning = self.hapticFeedbackWhenSpeedCamera
          break

    if self.frame >= self.speedCameraHapticEndFrame:
      self.speedCameraHapticEndFrame = -1

    if self.frame % self.blinking_frame == 0:
      self.blinking_signal = True
    elif self.frame % self.blinking_frame == self.blinking_frame / 2:
      self.blinking_signal = False



    can_sends = []

    # *** common hyundai stuff ***

    # tester present - w/ no response (keeps relevant ECU disabled)
    if (self.frame % 100 == 0 and not (self.CP.flags & HyundaiFlags.CANFD_CAMERA_SCC) and
        self.CP.openpilotLongitudinalControl and self.pedal_interceptor is None):
      # for longitudinal control, either radar or ADAS driving ECU
      addr, bus = 0x7d0, self.CAN.ECAN if self.CP.flags & HyundaiFlags.CANFD else 0
      if self.CP.flags & HyundaiFlags.CANFD_HDA2.value:
        addr, bus = 0x730, self.CAN.ECAN
      can_sends.append(make_tester_present_msg(addr, bus, suppress_response=True))

      # for blinkers
      if self.CP.flags & HyundaiFlags.ENABLE_BLINKERS:
        can_sends.append(make_tester_present_msg(0x7b1, self.CAN.ECAN, suppress_response=True))

    camera_scc = self.CP.flags & HyundaiFlags.CAMERA_SCC
    # CAN-FD platforms
    if self.CP.flags & HyundaiFlags.CANFD:
      hda2 = self.CP.flags & HyundaiFlags.CANFD_HDA2
      hda2_long = hda2 and self.CP.openpilotLongitudinalControl
      # steering control
      if camera_scc:
        can_sends.extend(hyundaicanfd.create_steering_messages_camera_scc(self.frame, self.packer, self.CP, self.CAN, CC, apply_steer_req, apply_torque, CS, apply_angle, steering_authority, angle_control))
      else:
        can_sends.extend(hyundaicanfd.create_steering_messages(self.packer, self.CP, self.CAN, CC.enabled, apply_steer_req, apply_torque, apply_angle, steering_authority, angle_control))

      # prevent LFA from activating on HDA2 by sending "no lane lines detected" to ADAS ECU
      if self.frame % 5 == 0 and hda2 and not camera_scc:
        can_sends.extend(hyundaicanfd.create_suppress_lfa(self.packer, self.CAN, CS))

      # LFA and HDA icons
      if self.frame % 5 == 0 and (not hda2 or hda2_long or camera_scc):
        can_sends.extend(hyundaicanfd.create_lfahda_cluster(
          self.packer, CS, self.CAN, CC.longActive, CC.latActive,
          suppress_camera_auto_disengage=bool(camera_scc and self.car_fingerprint in (
            CAR.GENESIS_GV70_1ST_GEN, CAR.KIA_SORENTO_HEV_4TH_GEN,
          )),
          dm_alert=hud_control.driverMonitoringAlert if (CS.adrv_0x161 is None or
                   (camera_scc and not self.CP.openpilotLongitudinalControl)) else 0,
        ))
        if not camera_scc:
          can_sends.extend(hyundaicanfd.create_lfa_icon_non_camera_scc(self.packer, CS, self.CAN, CC))

      # blinkers
      if hda2 and self.CP.flags & HyundaiFlags.ENABLE_BLINKERS:
        can_sends.extend(hyundaicanfd.create_spas_messages(self.packer, self.CAN, self.frame, CC.leftBlinker, CC.rightBlinker,
                                                           getattr(CS, "spas2", None)))
      # carrot-wip's own SPAS path (CanfdBlinkerControl -> CANFD_SPAS_BLINKERS, card.py) owns APRK/SPAS when it is on
      elif not self.CP.flags & HyundaiFlags.CANFD_SPAS_BLINKERS and (self.blinker_control or self.blinker_test or self.aprk_state or
                                                                      self.blinker_hold_change or self.blinker_hold_wait):
        can_sends.extend(self.aprk_blinkers(CC, CS))

      # blind-spot camera view on the cluster without the blinker (CanfdBvmView, any gear or speed, display only)
      if self.bvm_view:
        can_sends.extend(self.bvm_view_msg(CS))

      if self.camera_scc_params in [2, 3]:
        self.canfd_toggle_adas(CC, CS)
      if self.CP.openpilotLongitudinalControl:
        orient = getattr(CC, "orientationNED", None)
        pitch_rad = float(orient[1]) if (orient is not None and len(orient) == 3 and math.isfinite(orient[1])) else 0.0
        hud_lateral = None if camera_scc else self.display_lead_lateral.update(getattr(CS, "radarState", None), getattr(CS, "modelV2", None))
        stop_req_active = self.canfd_stopping.phase in (StopPhase.request, StopPhase.held)
        self.hyundai_jerk.make_jerk(self.CP, CS, accel, actuators, hud_control,
                                    accel_value_last=self.accel_value_last, pitch_rad=pitch_rad,
                                    stop_req_active=stop_req_active)
        self.hyundai_jerk.check_carrot_cruise(CC, CS, hud_control, stopping, accel, actuators.aTarget)

        if True: #not camera_scc:
          can_sends.extend(hyundaicanfd.create_ccnc_messages(
            self.CP, self.packer, self.CAN, self.frame, CC, CS, hud_control, apply_angle,
            left_lane_warning, right_lane_warning, self.enable_corner_radar, stopping,
            self.canfd_debug, self.paddle_mode, hud_lateral=hud_lateral,
            lead_filter=self.display_lead_lateral if camera_scc else None,
          ))
          if hda2:
            can_sends.extend(hyundaicanfd.create_adrv_messages(self.CP, self.packer, self.CAN, self.frame))
          else:
            can_sends.extend(hyundaicanfd.create_fca_warning_light(self.CP, self.packer, self.CAN, self.frame))
        if camera_scc:
          hud_lateral = self.display_lead_lateral.value
        if self.frame % 2 == 0:
          if self.CP.flags & HyundaiFlags.CAMERA_SCC.value:
            if CC.enabled:
              CS.stock_adopt_pending = False
            msg = None
            # stock cruise hand-over (carstate._update_stock_adopt): send nothing, so panda keeps forwarding the camera's
            # cruising SCC until openpilot engages
            if not getattr(CS, "stock_adopt_pending", False):
              msg, self.accel_value_last = hyundaicanfd.create_acc_control_scc2(
                self.packer, self.CAN, CC.enabled, self.accel_value_last, accel, stopping, CC.cruiseControl.override,
                set_speed_in_units, hud_control, self.hyundai_jerk, CS, self.canfd_stopping, hud_lateral=hud_lateral,
                pitch_rad=pitch_rad,
              )
            if msg is not None:
              can_sends.append(msg)
            can_sends.extend(hyundaicanfd.create_tcs_messages(self.packer, self.CAN, CS)) # for sorento SCC radar...
          else:
            msg, self.accel_value_last = hyundaicanfd.create_acc_control(
              self.packer, self.CAN, CC.enabled, self.accel_last, accel, stopping,
              CC.cruiseControl.override, set_speed_in_units, hud_control,
              self.hyundai_jerk.jerk_u, self.hyundai_jerk.jerk_l, CS, self.canfd_stopping,
              accel_value_last=self.accel_value_last, pitch_rad=pitch_rad,
            )
            can_sends.append(msg)
            self.accel_last = accel
      else:
        # button presses
        if self.camera_scc_params == 3: # camera scc but stock long
          send_button = self.make_spam_button(CC, CS)
          can_sends.extend(hyundaicanfd.forward_button_message(self.packer, self.CAN, self.frame, CS, send_button, self.MainMode_ACC_trigger, self.LFA_trigger))
        else:
          can_sends.extend(self.create_button_messages(CC, CS, use_clu11=False))
    else:
      if CS.lkas11 is not None:
        if self.lkas11_active:
          can_sends.append(hyundaican.create_lkas11(self.packer, self.frame, self.CP, apply_torque, apply_steer_req,
                                                    torque_fault, CS.lkas11, sys_warning, sys_state, CC.enabled,
                                                    hud_control.leftLaneVisible, hud_control.rightLaneVisible,
                                                    left_lane_warning, right_lane_warning, self.is_ldws_car,
                                                    dm_alert=hud_control.driverMonitoringAlert))
        self.lkas11_active = True

      if not self.CP.openpilotLongitudinalControl:
        can_sends.extend(self.create_button_messages(CC, CS, use_clu11=True))
      if self.CP.carFingerprint in CAN_GEARS["send_mdps12"] and CS.mdps12 is not None:  # send mdps12 to LKAS to prevent LKAS error
        can_sends.append(hyundaican.create_mdps12(self.packer, self.frame, CS.mdps12))

      casper_ev = self.CP.carFingerprint == CAR.HYUNDAI_CASPER_EV
      if self.frame % 2 == 0 and self.CP.openpilotLongitudinalControl and self.pedal_interceptor is None:
        self.hyundai_jerk.make_jerk(self.CP, CS, accel, actuators, hud_control)
        self.hyundai_jerk.check_carrot_cruise(CC, CS, hud_control, stopping, accel, actuators.aTarget)
        #jerk = 3.0 if actuators.longControlState == LongCtrlState.pid else 1.0
        use_fca = self.CP.flags & HyundaiFlags.USE_FCA.value
        if camera_scc:

          can_sends.extend(hyundaican.create_acc_commands_scc(self.packer, CC.enabled, accel, self.hyundai_jerk, int(self.frame / 2),
                                                          hud_control, set_speed_in_units, stopping,
                                                          CC.cruiseControl.override, casper_ev, CS, self.soft_hold_mode))
        else:
          can_sends.extend(hyundaican.create_acc_commands(self.packer, CC.enabled, accel, self.hyundai_jerk, int(self.frame / 2),
                                                hud_control, set_speed_in_units, stopping,
                                                CC.cruiseControl.override, use_fca, self.CP, CS, self.soft_hold_mode))


      # 20 Hz LFA MFA message
      if self.frame % 5 == 0 and self.CP.flags & HyundaiFlags.SEND_LFA.value:
        can_sends.append(hyundaican.create_lfahda_mfc(self.packer, CC, self.blinking_signal))

      # 5 Hz ACC options
      if self.frame % 20 == 0 and self.CP.openpilotLongitudinalControl and self.pedal_interceptor is None:
        if camera_scc:
          if CS.scc13 is not None:
            if casper_ev:
              #can_sends.append(hyundaican.create_acc_opt_copy(CS, self.packer))
              pass
          pass
        else:
          can_sends.extend(hyundaican.create_acc_opt(self.packer, self.CP))

      # 2 Hz front radar options
      if self.frame % 50 == 0 and self.CP.openpilotLongitudinalControl and not camera_scc and self.pedal_interceptor is None:
        can_sends.append(hyundaican.create_frt_radar_opt(self.packer))

    if self.pedal_interceptor is not None:
      pedal_active = (CC.longActive and not CS.pedal_interceptor_cruise_blocked and
                      not CS.pedal_interceptor_state.faulted and
                      not CC.cruiseControl.override and not CS.out.gasPressed and not CS.out.brakePressed)
      pedal_message = self.pedal_interceptor.update(self.frame, pedal_active, accel, CS.out.vEgo, hud_control.setSpeed)
      if pedal_message is not None:
        can_sends.append(pedal_message)

    new_actuators = actuators.as_builder()
    new_actuators.torque = apply_torque / self.params.STEER_MAX
    # torqueOutputCan reflects the steering authority value actually sent over CAN.
    # Torque-control platforms send the signed torque command, while angle-control
    # platforms send LKAS_ANGLE_MAX_TORQUE alongside the requested angle.
    new_actuators.torqueOutputCan = steering_authority if angle_control else apply_torque
    new_actuators.steeringAngleDeg = float(apply_angle)
    new_actuators.accel = accel
    new_actuators.stopObjectActive = bool(self.canfd_stopping is not None and self.canfd_stopping.stop_object_active)

    self.frame += 1
    return new_actuators, can_sends


  def create_button_messages(self, CC: structs.CarControl, CS: CarState, use_clu11: bool):
    can_sends = []
    if CS.out.brakePressed or CS.out.brakeHoldActive or CS.out.parkingBrake:
      return can_sends
    if use_clu11:
      if CS.clu11 is None:
        return can_sends

      if CC.cruiseControl.cancel:
        can_sends.append(hyundaican.create_clu11(self.packer, self.frame, CS.clu11, Buttons.CANCEL, self.CP))
      elif False: #CC.cruiseControl.resume:
        # send resume at a max freq of 10Hz
        if (self.frame - self.last_button_frame) * DT_CTRL > 0.1:
          # send 25 messages at a time to increases the likelihood of resume being accepted
          can_sends.extend([hyundaican.create_clu11(self.packer, self.frame, CS.clu11, Buttons.RES_ACCEL, self.CP)] * 25)
          if (self.frame - self.last_button_frame) * DT_CTRL >= 0.15:
            self.last_button_frame = self.frame

      if self.last_button_frame != self.frame:
        send_button = self.make_spam_button(CC, CS)
        if send_button > 0:
          can_sends.append(hyundaican.create_clu11_button(self.packer, self.frame, CS.clu11, send_button, self.CP))

    else:

      # carrot.. 왜 alt_cruise_button는 값이 리스트일까?, 그리고 왜? 빈데이터가 들어오는것일까?
      if CS.cruise_buttons_msg is not None and self.CP.flags & HyundaiFlags.CANFD_ALT_BUTTONS:
        try:
          cruise_buttons_msg_values = {key: value[0] for key, value in CS.cruise_buttons_msg.items()}
        except: # IndexError:
          #print("IndexError....")
          cruise_buttons_msg_values = None
          self.cruise_buttons_msg_cnt += 1
        if cruise_buttons_msg_values is not None:
          self.cruise_buttons_msg_values = cruise_buttons_msg_values
          self.cruise_buttons_msg_cnt = 0

      if (self.frame - self.last_button_frame) * DT_CTRL > 0.25:
        # cruise cancel
        if CC.cruiseControl.cancel:
          if (self.frame - self.last_button_frame) * DT_CTRL > 0.1:
            print("cruiseControl.cancel222222")
            if self.CP.flags & HyundaiFlags.CANFD_ALT_BUTTONS:
              #can_sends.append(hyundaicanfd.create_acc_cancel(self.packer, self.CP, self.CAN, CS.scc_control))
              if self.cruise_buttons_msg_values is not None:
                can_sends.append(hyundaicanfd.alt_cruise_buttons(self.packer, self.CP, self.CAN, Buttons.CANCEL, self.cruise_buttons_msg_values, self.cruise_buttons_msg_cnt))

            else:
              for _ in range(20):
                can_sends.append(hyundaicanfd.create_buttons(self.packer, self.CP, self.CAN, CS.buttons_counter+1, Buttons.CANCEL))
            self.last_button_frame = self.frame

        # cruise standstill resume
        elif False: #CC.cruiseControl.resume:
          if self.CP.flags & HyundaiFlags.CANFD_ALT_BUTTONS:
            # TODO: resume for alt button cars
            pass
          else:
            for _ in range(20):
              can_sends.append(hyundaicanfd.create_buttons(self.packer, self.CP, self.CAN, CS.buttons_counter+1, Buttons.RES_ACCEL))
            self.last_button_frame = self.frame

      ## button 스패밍을 안했을때...
      if self.last_button_frame != self.frame:
        dat = self.canfd_speed_control_pcm(CC, CS, self.cruise_buttons_msg_values)
        if dat is not None:
          for _ in range(self.button_spam3):
            can_sends.append(dat)
          self.cruise_buttons_msg_cnt += 1

    return can_sends

  def canfd_toggle_adas(self, CC, CS):
    trigger_min = -200
    trigger_start = 6
    self.MainMode_ACC_trigger = max(trigger_min, self.MainMode_ACC_trigger - 1)
    self.LFA_trigger = max(trigger_min, self.LFA_trigger - 1)
    if CS.out.brakeHoldActive or CS.out.parkingBrake:
      self.MainMode_ACC_trigger = trigger_min
      return
    if self.MainMode_ACC_trigger == trigger_min and self.LFA_trigger == trigger_min:
      if CC.enabled and not CS.MainMode_ACC and CS.out.vEgo > 3.:
        self.MainMode_ACC_trigger = trigger_start
      elif CC.latActive and CS.LFA_ICON == 0:
        self.LFA_trigger = trigger_start

  def canfd_speed_control_pcm(self, CC, CS, cruise_buttons_msg_values):

    alt_buttons = True if self.CP.flags & HyundaiFlags.CANFD_ALT_BUTTONS else False

    if alt_buttons and cruise_buttons_msg_values is None:
      return None

    send_button = self.make_spam_button(CC, CS)
    if send_button > 0:
      if alt_buttons:
        return hyundaicanfd.alt_cruise_buttons(self.packer, self.CP, self.CAN, send_button, cruise_buttons_msg_values, self.cruise_buttons_msg_cnt)
      else:
        return hyundaicanfd.create_buttons(self.packer, self.CP, self.CAN, CS.buttons_counter+1, send_button)

    return None


  def make_spam_button(self, CC, CS):
    if CS.out.brakePressed or CS.out.brakeHoldActive or CS.out.parkingBrake:
      self.activateCruise = 0
      return 0

    hud_control = CC.hudControl
    set_speed_in_units = hud_control.setSpeed * (CV.MS_TO_KPH if CS.is_metric else CV.MS_TO_MPH)
    target = int(set_speed_in_units+0.5)
    current = int(CS.out.cruiseState.speed * (CV.MS_TO_KPH if CS.is_metric else CV.MS_TO_MPH) + 0.5)
    v_ego_kph = CS.out.vEgo * CV.MS_TO_KPH

    send_button = 0
    activate_cruise = False

    if CC.enabled:
      if not CS.out.cruiseState.enabled:
        if (hud_control.leadVisible or v_ego_kph > 10.0) and self.activateCruise == 0:
          send_button = Buttons.RES_ACCEL
          self.activateCruise = 1
          activate_cruise = True
      elif CC.cruiseControl.resume:
        send_button = Buttons.RES_ACCEL
      elif target < current and current>= 31 and self.speed_from_pcm != 1:
        send_button = Buttons.SET_DECEL
      elif target > current and current < 160 and self.speed_from_pcm != 1:
        send_button = Buttons.RES_ACCEL
    elif CS.out.activateCruise > 0: # Negative values request cancellation, never RES.
      if (hud_control.leadVisible or v_ego_kph > 10.0) and self.activateCruise == 0:
        self.activateCruise = 1
        send_button = Buttons.RES_ACCEL
        activate_cruise = True

    if CS.out.brakePressed or CS.out.gasPressed:
      self.activateCruise = 0

    if send_button == 0:
      self.button_spamming_count = 0
      self.prev_clu_speed = current
      return 0

    speed_diff = self.prev_clu_speed - current
    spamming_max = self.button_spam1
    if CS.cruise_buttons[-1] != Buttons.NONE:
      self.last_button_frame = self.frame
      self.button_wait = self.button_spam2
      self.button_spamming_count = 0
    elif abs(self.button_spamming_count) >= spamming_max or abs(speed_diff) > 0:
      self.last_button_frame = self.frame
      self.button_wait = self.button_spam2 if abs(self.button_spamming_count) >= spamming_max else 7
      self.button_spamming_count = 0

    self.prev_clu_speed = current
    send_button_allowed = (self.frame - self.last_button_frame) > self.button_wait
    #CC.debugTextCC = "{} speed_diff={:.1f},{:.0f}/{:.0f}, button={}, button_wait={}, count={}".format(
    #  send_button_allowed, speed_diff, target, current, send_button, self.button_wait, self.button_spamming_count)

    if send_button_allowed or activate_cruise or (CC.cruiseControl.resume and self.frame % 2 == 0):
      self.button_spamming_count = self.button_spamming_count + 1 if send_button == Buttons.RES_ACCEL else self.button_spamming_count - 1
      return send_button
    else:
      self.button_spamming_count = 0
    return 0

class HyundaiJerk:
  def __init__(self):
    self.params = Params()
    self.jerk = 0.0
    self.jerk_u = self.jerk_l = 0.0
    self.cb_upper = self.cb_lower = 0.0
    self.jerk_u_min = 0.5
    self.carrot_cruise = 1
    self.carrot_cruise_accel = 0.0
    self.accel_request_history = deque(maxlen=max(1, round(CANFD_JERK_ERROR_DELAY / DT_CTRL)))
    self.jerk_error_filter = MyMovingAverage(max(1, round(CANFD_JERK_ERROR_FILTER_TIME / DT_CTRL)), 0.0)

  def check_carrot_cruise(self, CC, CS, hud_control, stopping, accel, a_target):
    carrot_cruise_decel = self.params.get_float("CarrotCruiseDecel")
    carrot_cruise_atc_decel = self.params.get_float("CarrotCruiseAtcDecel")
    if carrot_cruise_atc_decel >= 0 and 0 < hud_control.atcDistance < 500:
      carrot_cruise_decel = max(carrot_cruise_decel, carrot_cruise_atc_decel)
    self.carrot_cruise = 0
    if CS.out.carrotCruise > 0 and not CC.cruiseControl.override:
      if CS.softHoldActive == 0 and not stopping:
        if CS.out.vEgo > 10/3.6:
          if carrot_cruise_decel < 0:
            if (a_target > -0.1 or accel > -0.1):
              self.carrot_cruise = 1
              self.carrot_cruise_accel = 0.0
          else:
            self.carrot_cruise = 2
            carrot_cruise = min(accel, -carrot_cruise_decel * 0.01)
            self.carrot_cruise_accel = max(carrot_cruise, self.carrot_cruise_accel - 1.0 * DT_CTRL) #  점진적으로 줄임.
    if self.carrot_cruise == 0:
      self.carrot_cruise_accel = CS.out.aEgo

  def make_jerk(self, CP, CS, accel, actuators, hud_control, accel_value_last=None, pitch_rad=0.0,
                stop_req_active=False, fcw=False):
    canfd = bool(CP.flags & HyundaiFlags.CANFD)
    jerk_u_min = CANFD_JERK_UPPER_MIN if canfd else self.jerk_u_min
    if actuators.longControlState == LongCtrlState.stopping:
      if canfd and actuators.jerk != 0.0:
        self.jerk = float(actuators.jerk)
      else:
        self.jerk = jerk_u_min / 2 - CS.out.aEgo
    else:
      if canfd:
        jerk = float(actuators.jerk) if actuators.longControlState in (LongCtrlState.pid, LongCtrlState.starting) else 0.0
      else:
        jerk = actuators.jerk if actuators.longControlState == LongCtrlState.pid else 0.0
      self.jerk = jerk

    jerk_max_l = CANFD_JERK_LIMIT_MAX
    jerk_max_u = jerk_max_l
    if actuators.longControlState == LongCtrlState.off:
      self.jerk_u = jerk_max_u
      self.jerk_l = jerk_max_l
      self.cb_upper = self.cb_lower = 0.0
      self.accel_request_history.clear()
      self.jerk_error_filter.set_all(0.0)
    else:
      if canfd:
        tracking_error = 0.0
        tracking_error_active = actuators.longControlState == LongCtrlState.pid and not CS.out.brakePressed and not CS.out.gasPressed
        if tracking_error_active:
          self.accel_request_history.append(float(accel))
          request_is_sustained = False
          if len(self.accel_request_history) == self.accel_request_history.maxlen:
            delayed_accel = self.accel_request_history[0]
            request_is_sustained = delayed_accel < -1.0 and accel < -1.0 and abs(accel - delayed_accel) < 0.5
            if request_is_sustained:
              # Only assist when measured deceleration is weaker than both the
              # current request and the delay-aligned request. The current-request
              # comparison makes the assist release promptly while aReq unwinds.
              tracking_error = min(CS.out.aEgo - delayed_accel, CS.out.aEgo - accel)
          # Require sustained measured under-deceleration before slowly enabling
          # feedforward. Release it immediately once the plan unwinds or the vehicle
          # meets/exceeds either request, avoiding a filtered braking tail.
          if request_is_sustained and self.jerk <= CANFD_JERK_RELEASE_THRESHOLD and tracking_error > 0.0:
            filtered_tracking_error = self.jerk_error_filter.process(tracking_error)
          else:
            filtered_tracking_error = self.jerk_error_filter.set_all(0.0)
        else:
          self.accel_request_history.clear()
          filtered_tracking_error = self.jerk_error_filter.set_all(0.0)

        # 1:1 CAN-FD upper jerk contract in low/city shaping band (< 14 m/s);
        # preserve 2.0x planner jerk at highway/arterial speeds (>= 14 m/s).
        # Never elevate JerkLowerLimit during StopReq=1 hold (aReqValue == 0.0).
        v_ego = getattr(CS.out, "vEgo", 0.0)
        direct_upper = self.jerk if (self.jerk > 0.0 and v_ego < 14.0) else None
        direct_lower = None
        a_lamp = approach_accel_floor(pitch_rad)
        if (not stop_req_active
            and accel_value_last is not None and math.isfinite(accel_value_last)
            and accel_value_last > min(accel, a_lamp) + 0.01
            and not (actuators.longControlState == LongCtrlState.stopping and abs(accel_value_last) < 1e-6)
            and (actuators.longControlState == LongCtrlState.stopping
                 or (accel <= a_lamp + 1e-6 and v_ego <= 2.40))):
          direct_lower = CANFD_PRECHARGE_JERK_LOWER
        hazard = is_canfd_hazard_braking(
          accel,
          v_ego,
          radar_state=getattr(CS, "radarState", None),
          fcw=bool(fcw or getattr(hud_control, "visualAlert", None) == VisualAlert.fcw),
        )
        self.jerk_u, self.jerk_l = calculate_canfd_jerk_limits(accel, self.jerk, filtered_tracking_error,
                                                               direct_jerk_upper=direct_upper,
                                                               direct_jerk_lower=direct_lower,
                                                               hazard=hazard)
        self.cb_upper = self.cb_lower = 0.0
      else:
        self.jerk_u = min(max(self.jerk_u_min, self.jerk * 2.0), jerk_max_u)
        self.jerk_l = min(max(1.0, -self.jerk * 4.0), jerk_max_l)
        self.cb_upper = np.clip(0.9 + accel * 0.2, 0, 1.2)
        self.cb_lower = np.clip(0.8 + accel * 0.2, 0, 1.2)

