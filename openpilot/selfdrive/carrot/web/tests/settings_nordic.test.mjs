import assert from "node:assert/strict";
import { readFileSync } from "node:fs";
import test from "node:test";
import menu from "../src/features/settings/menu.json" with { type: "json" };
import { displaySetting, nordicFocus, rulerBounds, snapRulerValue, stepRulerValue } from "../src/features/settings/nordic/display.js";

const schema = JSON.parse(readFileSync(new URL("../../../carrot_settings.json", import.meta.url)));
const definitions = new Map(schema.params.map(item => [item.name, item]));

test("all 54 focus settings use the original storage schema and product labels", () => {
  const focus = menu.find(category => category.id === "FOCUS").groups.flatMap(group => group.params);
  assert.equal(focus.length, 54);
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

test("physical units and localized choices agree with the original storage values", () => {
  const cases = [
    ["MyDrivingMode", 3, "일반"],
    ["CanfdBlinkerHoldChange", false, "꺼짐"],
    ["StopDistanceCarrot", 550, "5.5 m"],
    ["CruiseOnDist", 2300, "23 m"],
    ["LeadDecelGap1", 425, "4.25 m/s²"],
    ["LeadDecelGap4", 800, "8.00 m/s²"],
    ["LanelessCentering", 120, "120%"],
    ["SteerActuatorDelay", 30, "0.30 초"],
    ["SteerActuatorDelay", 0, "자동"],
    ["LatSmoothSec", 13, "0.13 초"],
    ["AutoNaviSpeedCtrlEnd", 6, "6 초"],
    ["AutoNaviSpeedDecelRate", 120, "1.20 m/s²"],
  ];
  for (const [name, raw, expected] of cases) {
    assert.equal(displaySetting(definitions.get(name), "ko").label(raw), expected, name);
  }
});

test("four step buttons and decimal entry clamp to integer storage steps", () => {
  const distance = definitions.get("StopDistanceCarrot");
  const display = displaySetting(distance, "ko");
  assert.equal(stepRulerValue(distance.default, 5, distance), 650);
  assert.equal(stepRulerValue(650, -1, distance), 640);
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
