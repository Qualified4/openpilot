import assert from "node:assert/strict";
import { readFileSync } from "node:fs";
import test from "node:test";
import { koreanChoices, koreanSummaries } from "../src/features/settings/nordic/korean_text.js";
import menu from "../src/features/settings/menu.json" with { type: "json" };
import { directRulerValue, displaySetting, nordicDefault, nordicFocus, plainTitle, rulerBounds, snapRulerValue, stepRulerValue } from "../src/features/settings/nordic/display.js";

const schema = JSON.parse(readFileSync(new URL("../../../carrot_settings.json", import.meta.url)));
const definitions = new Map(schema.params.map(item => [item.name, item]));

test("all 42 focus settings use the original storage schema and product labels", () => {
  const focus = menu.find(category => category.id === "FOCUS").groups.flatMap(group => group.params);
  assert.equal(focus.length, 42);
  assert.deepEqual(new Set(focus), new Set(Object.keys(nordicFocus)));
  for (const name of focus) {
    const definition = definitions.get(name);
    assert.ok(definition, name);
    const display = displaySetting(definition, "ko");
    assert.ok(display.title && display.description, name);
    const { min, max, step } = rulerBounds(definition);
    assert.deepEqual([min, max, step], [definition.min, definition.max, definition.unit], name);
    assert.equal(snapRulerValue(min, definition), min, name);
    assert.equal(snapRulerValue(max, definition), max, name);
  }
});

test("catalog names never reach the screen with storage defaults, scales or raw keys", () => {
  assert.equal(displaySetting(definitions.get("CustomSteerDeltaDownLC"), "ko").title, "차로 변경 중 토크 풀림 한도");
  const listed = new Set(menu.flatMap(category => category.groups.filter(group => !group.hidden).flatMap(group =>
    group.params || group.groups.flatMap(section => section.params))));
  for (const definition of schema.params.filter(item => listed.has(item.name))) {
    const { title } = displaySetting(definition, "ko");
    assert.match(title, /[가-힣]/, definition.name);
    assert.doesNotMatch(title, /^[_*]|x0\.|\(-?\d/, definition.name);
  }
  assert.equal(plainTitle("LatSmoothSec(13)x0.01"), "LatSmoothSec");
  assert.equal(plainTitle("자동전원OFF(분)"), "자동전원OFF(분)");
});

test("physical units and localized choices agree with the original storage values", () => {
  const cases = [
    ["AutoRoadSpeedAdjust", -1, "항상 도로 제한속도로"],
    ["AutoTurnControl", 1, "차로 변경·회전"],
    ["AutoNaviSpeedCtrlMode", 2, "방지턱 포함"],
    ["TurnSpeedControlMode", 1, "카메라"],
    ["CanfdBlinkerHoldChange", false, "꺼짐"],
    ["TrafficStopDistanceAdjust", -150, "-1.5 m"],
    ["CruiseOnDist", 2300, "23 m"],
    ["LanelessCentering", 120, "120%"],
    ["SteerActuatorDelay", 30, "0.30 초"],
    ["SteerActuatorDelay", 0, "자동"],
    ["LatSmoothSec", 13, "0.13 초"],
    ["LateralTorqueKf", 85, "0.85"],
    ["SteerRatioRate", 100, "100%"],
    ["AutoNaviSpeedCtrlEnd", 6, "6 초"],
    ["AutoNaviSpeedDecelRate", 120, "1.20 m/s²"],
  ];
  assert.equal(displaySetting(definitions.get("CarrotCruiseAtcDecel"), "ko").entryText(-1), "기존 동작");
  for (const [name, raw, expected] of cases) {
    assert.equal(displaySetting(definitions.get(name), "ko").label(raw), expected, name);
  }
});

test("every Korean choice list names each stored value once, and every summary has a setting", () => {
  assert.equal(Object.keys(koreanChoices).length, 24);
  for (const [name, labels] of Object.entries(koreanChoices)) {
    const def = definitions.get(name);
    assert.equal(labels.length, def.max - def.min + 1, name);
    assert.equal(new Set(labels).size, labels.length, name);
    labels.forEach((label, index) => assert.equal(displaySetting(def, "ko").label(def.min + index), label, name));
  }
  for (const [name, summary] of Object.entries(koreanSummaries)) {
    assert.ok(definitions.has(name), name);
    assert.match(summary, /[가-힣].*\.$/, name);
  }
  assert.equal(displaySetting(definitions.get("TrafficLightDetectMode"), "en").label(1), "1");
});

test("each torque coefficient resets to auto independently without a GM selector", () => {
  const manual = { AccelFactor: 2500, Friction: 100, KpV: 140, KiV: 20, Kf: 85, Kd: 10 };
  for (const [suffix, raw] of Object.entries(manual)) {
    const def = definitions.get("LateralTorque" + suffix);
    assert.equal(nordicDefault(def), 0);
    for (const [lang, label] of [["ko", "0 · 자동"], ["en", "0 · Auto"], ["zh", "0 · 自动"]]) {
      const model = displaySetting(def, lang);
      assert.equal(model.label(0), label);
      assert.equal(Number(model.label(raw)), raw / (["AccelFactor", "Friction"].includes(suffix) ? 1000 : 100));
    }
  }
  const factor = definitions.get("LateralTorqueAccelFactor");
  assert.equal(stepRulerValue(0, 1, factor), 1000);
  assert.equal(stepRulerValue(1000, -1, factor), 0);
  assert.equal(directRulerValue(1, factor), 1000);
  assert.equal(definitions.has("LateralTorqueCustom"), false);
});

test("step buttons and drag snapping respect limits and sentinel values", () => {
  const distance = { name: "Distance", min: 200, max: 1000, default: 600, unit: 10, display_unit: "distanceCm" };
  const display = displaySetting(distance, "ko");
  assert.equal(stepRulerValue(distance.default, 5, distance), 650);
  assert.equal(stepRulerValue(650, -1, distance), 640);
  assert.equal(directRulerValue(5.46 * display.scale, distance), 546);
  assert.equal(snapRulerValue(5.46 * display.scale, distance), 550);
  assert.equal(snapRulerValue(1.25 * display.scale, distance), 200);
  assert.equal(snapRulerValue(11.65 * display.scale, distance), 1000);

  const sentinel = { min: -1, max: 100, unit: 10 };
  assert.equal(stepRulerValue(-1, 1, sentinel), 0);
  assert.equal(stepRulerValue(0, -1, sentinel), -1);
  assert.equal(stepRulerValue(0, 1, sentinel), 10);

  const gap = { min: 0, max: 69, unit: 1, nonzero_min: 31 };
  assert.equal(stepRulerValue(0, 1, gap), 31);
  assert.equal(stepRulerValue(31, -1, gap), 0);
});

test("volume reset uses the device defaults within the normal param_set range", () => {
  for (const [name, expected] of [["SoundVolumeAdjust", 100], ["SoundVolumeAdjustEngage", 10]]) {
    const def = definitions.get(name);
    assert.equal(nordicDefault(def), expected);
    assert.equal(directRulerValue(expected, def), expected);
  }
});

test("direct input preserves storage integers and ruler steps use a zero-based grid", () => {
  for (let i = 2; i <= 5; i++) {
    const def = definitions.get("CruiseSpeed" + i);
    assert.equal(directRulerValue(100, def), 100);
    const next = stepRulerValue(100, 1, def);
    assert.equal(next, 110);
    assert.equal(stepRulerValue(next, -1, def), 100);
  }
  const def = definitions.get("TrafficStopDistanceAdjust");
  assert.equal(directRulerValue(-1.5 * displaySetting(def, "ko").scale, def), -150);
  assert.equal(directRulerValue(-900, def), -600);
});
