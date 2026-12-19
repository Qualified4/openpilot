/* Storage units follow the server catalog. Volume defaults follow params_keys.h. */
export const quickSettings = ["MyDrivingMode", "StopDistanceCarrot", "LanelessCentering", "CanfdBlinkerHoldChange"];

const focus = {
  AlwaysLateral: ["크루즈 없이도 조향 유지", "크루즈가 꺼져 있어도 조건이 맞으면 조향을 보조합니다."],
  LanelessCentering: ["차선 중앙 유지", "레인리스 주행에서 차로 중앙으로 돌아오는 힘을 조절합니다.", "약하게", "강하게", "lane"],
  SteerActuatorDelay: ["핸들 미리 돌리기", "조향 반응 지연을 보상합니다. 0은 자동 학습입니다.", "늦게", "일찍", "early", 100, "timeSec"],
  LatSmoothSec: ["조향 반응 속도", "목표 곡률이 바뀔 때 조향을 얼마나 부드럽게 이어갈지 정합니다.", "민첩하게", "부드럽게", "lag", 100, "timeSec"],
  LaneChangeYellowSolid: ["노란 실선 자동 차로 변경 차단", "인식한 노란 실선 방향으로 차로 변경을 기다립니다."],
  CustomSR: ["조향비", "핸들 각도와 바퀴 각도의 비율입니다. 0은 자동 학습값을 사용합니다.", "낮게", "높게", "", 10],
  LaneChangeDelay: ["차로 변경 대기 시간", "방향지시등을 켠 뒤 차로 변경을 시작하기까지 기다리는 시간입니다.", "짧게", "길게", "", 10, "timeSec"],
  AutoTurnControl: ["경로에 따른 차로 변경·회전", "내비 경로에 따라 차로 변경, 회전, 속도 제어를 선택합니다."],
  AutoTurnControlRightLaneChange: ["우회전 전 차로 변경 거리", "우회전이나 우측 분기 전 차로 변경 조건을 확인할 거리입니다.", "가까이서", "멀리서", "", 1, "metres"],
  LateralTorqueCustom: ["조향 힘 직접 조정", "저장한 조향 힘과 마찰 보정값을 사용합니다."],
  LateralTorqueAccelFactor: ["조향 힘 환산 계수", "목표 횡가속을 조향 힘으로 환산하는 계수입니다.", "낮게", "높게", "", 1000],
  LateralTorqueFriction: ["미세 조향 민감도", "작은 조향에도 반응하도록 조향 마찰을 보정합니다.", "둔하게", "민감하게", "", 1000],
  LateralTorqueKpV: ["즉시 쏠림 보정", "조향 오차가 커질 때 되돌리는 힘을 조절합니다.", "약하게", "강하게", "", 100],
  LateralTorqueKiV: ["누적 쏠림 보정", "한쪽으로 계속 쏠리는 조향 오차를 보정합니다.", "약하게", "강하게", "", 100],
  LateralTorqueKf: ["커브 예측 보정", "앞으로 올 커브를 조향에 미리 반영하는 강도입니다.", "약하게", "강하게", "", 100],
  MyDrivingMode: ["드라이브 모드", "가속과 감속의 전체 성격을 고릅니다."],
  CruiseGapLevels: ["차간 거리 단계 수", "차간 버튼으로 순환할 단계 수를 고릅니다."],
  LeadAccelResponse: ["앞차 따라가는 반응", "차간 단계에 공통으로 적용할 추종 반응을 고릅니다."],
  DynamicTFollowLC: ["앞차가 비킬 때 반응", "앞차가 옆 차로로 빠질 때 수치가 낮을수록 간격을 더 빨리 좁힙니다.", "빠르게", "느긋하게"],
  LeadVisionDecel: ["비전 앞차 감속 미리 반영", "레이더와 주행 모델이 같은 앞차를 볼 때 모델이 감지한 더 강한 감속을 미리 반영합니다. Light Speed 2에서는 아직 검증 전입니다."],
  AutoGasTokSpeed: ["가속 페달 톡 시작 속도", "가속 페달을 짧게 밟았다 뗄 때 기능이 작동하는 최소 속도입니다.", "낮게", "높게"],
  CruiseOnDist: ["앞차 접근 시 크루즈 시작 거리", "가속 페달을 뗀 뒤 크루즈를 켤 앞차와의 거리입니다.", "가깝게", "멀리서", "gap"],
  CruiseSpeedUnitBasic: ["크루즈 버튼 속도 간격", "크루즈 버튼을 누를 때 속도가 한 번에 바뀌는 폭입니다.", "조금씩", "크게"],
  MyDrivingModeAuto: ["드라이브 모드 자동 전환", "주행 흐름에 따라 안전 모드와 자동으로 오갈 모드를 고릅니다."],
  StopDistanceCarrot: ["정차 거리", "멈춰 선 앞차 뒤에 남기는 여유 거리입니다.", "가깝게", "여유롭게", "gap"],
  VehicleNaviCanControl: ["차량 내비 감속 연동", "차량 내비의 카메라와 과속방지턱 정보를 반영할 조건을 고릅니다."],
  VehicleNaviSectionAvgControl: ["구간 단속 평균속도 제어", "차량 내비의 구간 단속 평균속도를 유지하도록 속도를 조절합니다."],
  AutoNaviSpeedCtrlEnd: ["과속카메라 감속 여유", "카메라 도달 전 감속을 완료할 시간입니다.", "짧게", "길게", "camera"],
  AutoCurveSpeedFactor: ["커브 감속", "값이 클수록 커브를 더 천천히 통과합니다.", "빠르게", "천천히", "speed"],
  AutoNaviSpeedCtrlMode: ["내비 감속 대상", "과속카메라, 방지턱, 이동식 카메라 중 감속할 대상을 고릅니다."],
  AutoNaviSpeedDecelRate: ["과속카메라 접근 감속도", "값이 작으면 더 먼 곳에서 감속을 시작합니다.", "완만하게", "강하게", "", 100, "decelMps2"],
  AutoRoadSpeedAdjust: ["도로 제한속도 반영", "도로 제한속도를 크루즈 속도에 반영하는 정도입니다.", "적게", "많이"],
  AutoSpeedUptoRoadSpeedLimit: ["도로 제한속도까지 자동 가속", "앞차에 따라 속도를 올릴 때 적용할 제한속도 대비 비율입니다.", "낮게", "높게"],
  AutoNaviSpeedBumpSpeed: ["과속방지턱 통과 속도", "과속방지턱을 넘을 때 맞추는 속도입니다.", "천천히", "빠르게"],
  TurnSpeedControlMode: ["회전 속도 제어 기준", "카메라 영상 또는 내비 경로 중 회전 판단에 쓸 정보를 고릅니다."],
  MapTurnSpeedFactor: ["경로 회전 속도", "내비 경로를 반영할 때 값이 작으면 더 많이 감속합니다.", "천천히", "빠르게"],
  CarrotCruiseAtcDecel: ["자동 회전 감속도", "자동 회전 중 적용할 감속도입니다. −1은 기존 동작을 유지합니다.", "완만하게", "강하게", "", 100, "decelMps2"],
  CcncExtendedDisplay: ["계기판 주변 차량 표시", "지원 차량의 계기판에 주변 차량과 차선 정보를 더 자세히 표시합니다."],
  CanfdBlinkerHoldChange: ["차로 변경 깜빡이 유지", "운전자가 요청한 차로 변경이 끝날 때까지 깜빡이를 유지합니다."],
  CanfdBlinkerKick: ["차선 넘을 때 자동 깜빡이", "깜빡이 없이 차선을 넘기 시작하면 해당 방향 깜빡이를 잠깐 켭니다."],
  CanfdBlinkerKickModel: ["자동 차로 변경 깜빡이", "모델이 시작한 차로 변경에도 깜빡이를 켭니다."],
  CanfdBlinkerHoldWait: ["차로 변경 대기 중 깜빡이 유지", "옆 차로 차량 등으로 기다리는 동안 방향지시등을 유지합니다."],
  CanfdBvmReverse: ["후진 시 후측방 카메라", "R 기어에서 계기판에 고른 쪽 후측방 영상을 자동으로 띄웁니다. 외부 깜빡이는 켜지지 않습니다."],
  CcncClusterDisplay: ["계기판 순정형 주행 표시", "지원 차량의 순정 계기판에 차선, 차간 거리와 주행 보조 상태를 표시합니다."],
  CcncTrafficBackground: ["계기판 정지·출발 배경", "지원 차량의 계기판에서 정지와 출발 상태를 배경색으로 표시합니다."],
  RecordRoadCam: ["주행 영상 저장", "기기에 저장할 주행 카메라 영상 범위를 고릅니다."],
  SoundVolumeAdjust: ["안내음 크기", "일반 안내음의 음량을 조절합니다."],
  SoundVolumeAdjustEngage: ["주행 보조 시작·해제 소리", "주행 보조를 켜거나 끌 때 나는 소리의 음량입니다."],
};
for (let gap = 1; gap <= 4; gap += 1) {
  focus[`LeadDecelGap${gap}`] = [`차간 ${gap}단계 감속 여유`, "앞차 급제동을 가정한 감속도입니다. 값이 클수록 간격이 넓어집니다.", "가깝게", "여유롭게", "gap"];
  focus[`LeadAccelResponseTF${gap}`] = [`앞차 따라가는 반응 ${gap}단계`, `차간 거리 ${gap}단계에서만 적용할 추종 반응입니다.`];
}

const units = {
  distanceCm: [100, "m", "m", "m"],
  metres: [1, "m", "m", "m"],
  timeSec: [1, "초", "s", "秒"],
  timeMin: [1, "분", "min", "分"],
  timeMs: [1, "ms", "ms", "ms"],
  speedKph: [1, "km/h", "km/h", "km/h"],
  percent: [1, "%", "%", "%"],
  degree: [1, "°", "°", "°"],
  decelMps2: [100, "m/s²", "m/s²", "m/s²"],
};

const choiceLabels = {
  AutoTurnControl: [["끄기", "차로 변경·회전", "차로 변경·회전과 감속", "감속만"], ["Off", "Lane change and turn", "Lane change, turn and speed", "Speed only"], ["关闭", "变道和转向", "变道、转向和减速", "仅减速"]],
  AutoNaviSpeedCtrlMode: [["끄기", "과속카메라", "방지턱 포함", "이동식 단속까지"], ["Off", "Speed cameras", "Include speed bumps", "Include mobile cameras"], ["关闭", "测速摄像头", "含减速带", "含移动测速"]],
  TurnSpeedControlMode: [["끄기", "카메라", "카메라·경로", "항상 경로"], ["Off", "Camera", "Camera and route", "Always route"], ["关闭", "摄像头", "摄像头和路线", "始终按路线"]],
  MyDrivingMode: [["에코", "안전", "일반", "고속"], ["Eco", "Safe", "Normal", "Highway"], ["节能", "安全", "普通", "高速"]],
  RecordRoadCam: [["끄기", "전방", "전방 + 광각"], ["Off", "Front", "Front + wide"], ["关闭", "前方", "前方和广角"]],
  CanfdBvmReverse: [["끄기", "왼쪽", "오른쪽"], ["Off", "Left", "Right"], ["关闭", "左侧", "右侧"]],
  MyDrivingModeAuto: [["수동", "일반 ↔ 안전", "에코 ↔ 안전"], ["Manual", "Normal ↔ Safe", "Eco ↔ Safe"], ["手动", "普通 ↔ 安全", "节能 ↔ 安全"]],
};

export const nordicFocus = Object.freeze(focus);

// Related focus settings are listed next to each other; each run gets a small
// label ([ko, en, zh]) in the settings list. The storage keys are unchanged.
export const nordicSubgroups = Object.freeze([
  [["조향 기본", "Steering basics", "转向基础"], ["AlwaysLateral", "LanelessCentering"]],
  [["조향 반응", "Steering response", "转向响应"], ["SteerActuatorDelay", "LatSmoothSec", "CustomSR"]],
  [["차로 변경·자동 회전", "Lane change & auto turn", "变道与自动转向"], ["LaneChangeDelay", "LaneChangeYellowSolid", "AutoTurnControl", "AutoTurnControlRightLaneChange"]],
  [["조향 토크", "Steering torque", "转向扭矩"], ["LateralTorqueCustom", "LateralTorqueAccelFactor", "LateralTorqueFriction", "LateralTorqueKpV", "LateralTorqueKiV", "LateralTorqueKf"]],
  [["주행 모드", "Driving mode", "驾驶模式"], ["MyDrivingMode", "MyDrivingModeAuto"]],
  [["차간 단계별 거리", "Following gap by level", "各档车距"], ["CruiseGapLevels", "LeadDecelGap1", "LeadDecelGap2", "LeadDecelGap3", "LeadDecelGap4"]],
  [["앞차 추종 반응", "Lead follow response", "跟车响应"], ["LeadAccelResponse", "LeadAccelResponseTF1", "LeadAccelResponseTF2", "LeadAccelResponseTF3", "LeadAccelResponseTF4", "DynamicTFollowLC"]],
  [["정차·크루즈 시작", "Stopping & cruise start", "停车与巡航启动"], ["StopDistanceCarrot", "CruiseOnDist", "AutoGasTokSpeed", "CruiseSpeedUnitBasic"]],
  [["내비·과속카메라 감속", "Navigation & camera slowing", "导航与测速减速"], ["AutoNaviSpeedCtrlMode", "VehicleNaviCanControl", "VehicleNaviSectionAvgControl", "AutoNaviSpeedDecelRate", "AutoNaviSpeedCtrlEnd", "AutoNaviSpeedBumpSpeed"]],
  [["도로 제한속도", "Road speed limit", "道路限速"], ["AutoRoadSpeedAdjust", "AutoSpeedUptoRoadSpeedLimit"]],
  [["커브·회전 속도", "Curve & turn speed", "弯道与转弯速度"], ["AutoCurveSpeedFactor", "TurnSpeedControlMode", "MapTurnSpeedFactor", "CarrotCruiseAtcDecel"]],
  [["계기판 표시", "Cluster display", "仪表显示"], ["CcncExtendedDisplay", "CcncClusterDisplay", "CcncTrafficBackground"]],
  [["차로 변경 깜빡이", "Lane change signals", "变道转向灯"], ["CanfdBlinkerKick", "CanfdBlinkerKickModel", "CanfdBlinkerHoldChange", "CanfdBlinkerHoldWait"]],
  [["후진 카메라", "Reverse camera", "倒车摄像头"], ["CanfdBvmReverse"]],
]);
const subgroupByName = new Map(nordicSubgroups.flatMap(([labels, names]) => names.map(name => [name, labels])));

export function subgroupLabel(name, lang) {
  const labels = subgroupByName.get(name);
  return labels ? labels[lang === "ko" ? 0 : lang === "zh" ? 2 : 1] : "";
}

export function nordicDefault(def) {
  if (def.name === "SoundVolumeAdjust") return 100;
  if (def.name === "SoundVolumeAdjustEngage") return 10;
  return def.default;
}

export function displayRaw(def, value) {
  if (/^LeadDecelGap[1-4]$/.test(def.name) &&
      !(Number(value) >= def.min && Number(value) <= def.max)) return def.default;
  return value;
}

const additionalKoreanTitles = new Map([
  ["TrafficStopDistanceAdjust", "신호 정차 위치 보정"],
  ["SteerRatioRate", "학습 조향비 반영 비율"],
]);

export function displaySetting(def, lang) {
  const [title, description, lower, upper, viz, divisor, forcedUnit] = focus[def.name] || [];
  const lc = lang === "ko" ? 1 : lang === "zh" ? 3 : 2;
  const unit = units[forcedUnit || def.display_unit] || [1, "", "", ""];
  const scale = divisor || unit[0];
  const suffix = unit[lc];
  const precision = Math.max(0, Math.ceil(Math.log10(scale)));
  const minimum = def.name === "StopDistanceCarrot" ? 1 : forcedUnit === "decelMps2" || def.display_unit === "decelMps2" || forcedUnit === "timeSec" && scale === 100 ? 2 : 0;
  const digits = new Intl.NumberFormat("en", { useGrouping: false, minimumFractionDigits: minimum, maximumFractionDigits: precision });
  const number = value => digits.format(Number(value) / scale);
  const label = value => {
    value = displayRaw(def, value);
    if (Number(value) === -1 && def.name === "AutoRoadSpeedAdjust") return ["항상 도로 제한속도로", "Always use road limit", "始终按道路限速"][lc - 1];
    const zero = Number(value) === 0 && def.zero_label;
    if (Number(value) === 0 && !zero && (def.name === "SteerActuatorDelay" || def.name === "CustomSR")) {
      return (lc === 1 ? "자동" : lc === 3 ? "自动" : "Auto");
    }
    if (zero) return zero[lang] || zero.en;
    if (Number(value) === -1 && def.name === "CarrotCruiseAtcDecel") {
      return lc === 1 ? "기존 동작" : lc === 3 ? "原有行为" : "Unchanged";
    }
    const declared = def.options?.[lang] || def.options?.en || def.options?.ko;
    const choices = declared || choiceLabels[def.name]?.[lc - 1];
    const choice = choices?.[Number(value) - Number(def.min)];
    if (choice !== undefined) return choice;
    if (Number(def.min) === 0 && Number(def.max) === 1 && (!def.control || def.control === "toggle")) {
      return (lc === 1 ? ["꺼짐", "켜짐"] : lc === 3 ? ["关闭", "开启"] : ["Off", "On"])[Number(value)] ?? String(value);
    }
    if (!Number.isFinite(Number(value)) || value === null || value === "") return "—";
    return number(value) + (suffix && suffix !== "%" && suffix !== "°" ? " " : "") + suffix;
  };
  return {
    title: lang === "ko" ? title || additionalKoreanTitles.get(def.name) : undefined,
    description: lang === "ko" ? description : undefined,
    lower: lang === "ko" ? lower : undefined,
    upper: lang === "ko" ? upper : undefined,
    viz,
    scale,
    suffix,
    number,
    entryText: value => Number(value) === -1 && def.name === "CarrotCruiseAtcDecel" ? label(value) : number(value),
    label,
  };
}

export function rulerBounds(def) {
  const min = Number(def.min);
  const max = Number(def.max);
  const step = Math.max(1, Number(def.unit) || 1);
  return { min, max, step };
}

export function directRulerValue(raw, def) {
  const value = Math.max(def.min, Math.min(def.max, Math.round(raw)));
  return value > 0 && value < def.nonzero_min ? Number(def.nonzero_min) : value;
}

export function snapRulerValue(raw, def) {
  const { min, max, step } = rulerBounds(def);
  if (raw <= min) return min;
  if (raw >= max) return max;
  return directRulerValue(Math.round(raw / step) * step, def);
}

export function stepRulerValue(raw, ticks, def) {
  const { step } = rulerBounds(def);
  const index = ticks > 0 ? Math.floor(raw / step) : Math.ceil(raw / step);
  const next = (index + ticks) * step;
  if (ticks < 0 && next > 0 && next < Number(def.nonzero_min)) return 0;
  return directRulerValue(next, def);
}
