// Display order only. Keep each item's actual group for search, risk checks,
// profiles, storage and history. Unranked entries retain catalog order.
const priorities = {
  gap: ["StopDistanceCarrot", "MyDrivingMode", "CruiseGapLevels", "MyDrivingModeAuto", "LeadAccelResponse", "CruiseOnDist"],
  steer: [
    "LateralTorqueCustom", "LateralTorqueAccelFactor", "LateralTorqueFriction",
    "LateralTorqueKpV", "LateralTorqueKiV", "LateralTorqueKf",
    "AlwaysLateral", "LanelessCentering", "SteerActuatorDelay", "LatSmoothSec", "CustomSR", "SteerRatioRate",
  ],
  lane: ["LaneChangeDelay", "CanfdBlinkerHoldChange", "LaneChangeYellowSolid", "LaneChangeBsd", "LaneChangeNeedTorque", "AutoTurnControl", "AutoTurnControlRightLaneChange", "CanfdBlinkerHoldWait"],
  speed: ["AutoNaviSpeedCtrlMode", "AutoRoadSpeedAdjust", "AutoCurveSpeedFactor", "TurnSpeedControlMode", "AutoNaviSpeedDecelRate", "VehicleNaviCanControl", "AutoRoadSpeedLimitOffset"],
  hardware: ["CcncExtendedDisplay", "CcncClusterDisplay", "CanfdHDA2", "HyundaiCanfdClusterDirectTx", "UseWideCamera", "EnableRadarTracks", "DriverMonitoringMode"],
  device: ["RecordRoadCam", "SoundVolumeAdjust", "SoundVolumeAdjustEngage", "ShowCustomBrightness", "OnroadAutoBrightnessMin", "ShowMiciFace"],
  general: ["AutoCruiseControl", "AutoEngage", "SoftHoldOnCancel", "CruiseButtonMode"],
  favorites: ["StopDistanceCarrot", "MyDrivingMode", "CruiseGapLevels", "LanelessCentering", "CanfdBlinkerHoldChange"],
};

export function settingSection(group, name) {
  if (priorities.lane.includes(name) || /INDICATORS/.test(group) || /^CanfdBlinker/.test(name)) return "lane";
  if (/VEH_|CCNC|SYS_CAMERA/.test(group)) return "hardware";
  if (/GAP|CRUISE/.test(group)) return "gap";
  if (/STEER/.test(group)) return "steer";
  if (/SPEED/.test(group)) return "speed";
  if (/DEVICE|DISP_|SYS_/.test(group)) return "device";
  return "general";
}

export function prioritize(entries, section) {
  const names = priorities[section] || [];
  const rank = ({ item }) => {
    const i = names.indexOf(item.name);
    return i < 0 ? names.length : i;
  };
  return [...entries].sort((a, b) => rank(a) - rank(b));
}
