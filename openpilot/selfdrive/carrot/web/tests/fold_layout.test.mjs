import assert from "node:assert/strict";
import { readFileSync } from "node:fs";
import test from "node:test";

import "../js/realtime/raw_capnp.js";
import menu from "../src/features/settings/menu.json" with { type: "json" };
import { prioritize, settingSection } from "../src/features/settings/nordic/priority.js";

test("Fold categories put frequent controls first without changing catalog order or group identity", () => {
  const catalog = menu.filter(category => category.id !== "EXCLUDED").flatMap(category =>
    category.groups.flatMap(group => (group.groups || [group]).flatMap(subgroup =>
      subgroup.params.map(name => ({ group: group.id, item: { name } })))));
  const leading = {
    gap: ["StopDistanceCarrot", "MyDrivingMode", "CruiseGapLevels"],
    steer: [
      "LateralTorqueAccelFactor", "LateralTorqueFriction",
      "LateralTorqueKpV", "LateralTorqueKiV", "LateralTorqueKf", "LateralTorqueKd",
      "AlwaysLateral", "LanelessCentering", "SteerActuatorDelay", "LatSmoothSec", "CustomSR", "SteerRatioRate",
    ],
    lane: ["LaneChangeDelay", "CanfdBlinkerHoldChange", "LaneChangeYellowSolid"],
    speed: ["AutoNaviSpeedCtrlMode", "AutoRoadSpeedAdjust", "AutoCurveSpeedFactor"],
    hardware: ["CcncExtendedDisplay", "CcncClusterDisplay", "CanfdHDA2", "HyundaiCanfdClusterDirectTx", "UseWideCamera"],
    device: ["RecordRoadCam", "SoundVolumeAdjust", "SoundVolumeAdjustEngage"],
    general: ["AutoCruiseControl", "AutoEngage", "SoftHoldOnCancel"],
  };
  const sections = {};
  for (const row of catalog) {
    const id = settingSection(row.group, row.item.name);
    (sections[id] ??= []).push(row);
  }
  assert.deepEqual(Object.keys(sections).sort(), Object.keys(leading).sort());
  for (const [id, names] of Object.entries(leading)) {
    const entries = Object.freeze(sections[id]);
    const sorted = prioritize(entries, id);
    assert.deepEqual(sorted.slice(0, names.length).map(row => row.item.name), names);
    assert.deepEqual(new Set(sorted), new Set(entries));
    assert.equal(sorted.length, entries.length);
  }
  assert.deepEqual(prioritize(catalog, "all"), catalog);
  const favorites = catalog.filter(row => ["UseWideCamera", "CruiseGapLevels", "StopDistanceCarrot"].includes(row.item.name));
  assert.deepEqual(prioritize(favorites, "favorites").map(row => row.item.name),
    ["StopDistanceCarrot", "CruiseGapLevels", "UseWideCamera"]);
});

test("the car views and device illustration ship as transparent WebP assets", () => {
  for (const name of ["sonata-side", "sonata-top", "sonata-aero-top", "mici-face"]) {
    const bytes = readFileSync(new URL(`../assets/${name}.webp`, import.meta.url));
    assert.equal(bytes.toString("ascii", 0, 4), "RIFF");
    assert.equal(bytes.toString("ascii", 8, 16), "WEBPVP8X");
    assert.ok(bytes[20] & 0x10);
  }
});

test("device card reads per-core usage and temperatures from a binary deviceState event", () => {
  // Encoded with capnp encode using cereal/log.capnp Event and synthetic readings.
  const event = Buffer.from(
    "AAAAAB8AAAAAAAAAAgABAAAAAAAAAAAABQAAAAAAAAAAAAAADwAKAAAAAAAAAAAAAAAAAAAAAAAAAAAA" +
    "AAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAA" +
    "AAAHAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAIQAAABQAAAAAAAAA" +
    "AAAAAAAAAAAAAAAAGQAAAEIAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAA" +
    "AAAoQgAAOEINJRZAHhktFA==", "base64");
  const decoded = globalThis.CarrotRawCapnp.decodeDeviceMetrics(Uint8Array.from(event).buffer);
  assert.deepEqual(decoded.cpuTempC, [42, 46]);
  assert.deepEqual(decoded.cpuUsagePercent, [13, 37, 22, 64, 30, 25, 45, 20]);
});

test("the shared Tailscale icon lights only the middle row and bottom center", () => {
  const html = readFileSync(new URL("../index.html", import.meta.url), "utf8");
  const icon = html.match(/class="fold-vpn">\s*<svg[^>]*>([\s\S]*?)<\/svg>/)[1];
  const dots = opacity => {
    const group = icon.split(`<g opacity="${opacity}">`)[1].split("</g>")[0];
    return Array.from(group.matchAll(/<circle cx="(\d+)" cy="(\d+)"/g), match => match.slice(1).map(Number));
  };
  assert.deepEqual(dots(1), [[4, 12], [12, 12], [20, 12], [12, 20]]);
  assert.deepEqual(dots(0.28), [[4, 4], [12, 4], [20, 4], [4, 20], [20, 20]]);
});
