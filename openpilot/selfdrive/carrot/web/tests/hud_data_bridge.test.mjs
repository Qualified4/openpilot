import assert from "node:assert/strict";
import { readFileSync } from "node:fs";
import test from "node:test";
import vm from "node:vm";

import {
  CarrotHudDataBridge,
  createCruiseOverrideHold,
  deriveVehicleHudPayload,
  deriveCruiseOverride,
  isCruiseDisplayVisible,
  resolveLaneModeState,
  resolveCruiseKph,
  resolveTrafficState,
  vehicleHudSignature,
  withVehicleHudFields,
} from "../src/features/drive/contents/vision/hud/data_bridge.js";

const rawSource = readFileSync(new URL("../js/realtime/vision_raw.js", import.meta.url), "utf8");

test("navigation owner stays distinct from HDA deceleration across transport loss", () => {
  const state = { carState: { vCruise: 80 }, carrotMan: {
    naviOwner: "naver_v1", naviLifecycle: "guiding", remote: "",
    desiredSource: "hda", desiredSpeed: 40, decelProvider: "hda",
  }};
  const payload = deriveVehicleHudPayload(state);
  assert.equal(payload.navigationLabel, "NAVER");
  assert.equal(payload.cruiseOverride.label, "HDA cam");
  assert.equal(withVehicleHudFields({}, payload).navigationLabel, "NAVER");
  assert.notEqual(vehicleHudSignature(payload), vehicleHudSignature({ ...payload, navigationLabel: "TMAP" }));
  state.carrotMan.naviLifecycle = "idle";
  state.carrotMan.remote = "192.0.2.1";
  assert.equal(deriveVehicleHudPayload(state).navigationLabel, "");
});

// Cluster parity: carState.evModeValid & evModeActive drive the green EV telltale.
test("EV telltale requires both valid and active", () => {
  assert.equal(deriveVehicleHudPayload({ carState: { evModeValid: true, evModeActive: true } }).evActive, true);
  assert.equal(deriveVehicleHudPayload({ carState: { evModeValid: false, evModeActive: true } }).evActive, false);
  assert.equal(deriveVehicleHudPayload({ carState: { evModeValid: true, evModeActive: false } }).evActive, false);
  assert.equal(deriveVehicleHudPayload({}).evActive, false);
});

test("lane mode separates user request, planner result and final control", () => {
  assert.deepEqual(resolveLaneModeState({
    carState: { useLaneLineSpeed: 50 },
    lateralPlan: { useLaneLines: false },
    controlsState: { activeLaneLine: false },
  }), {
    requested: true,
    planned: false,
    controlled: false,
    pathActive: false,
    presentation: "armed",
  });
  assert.deepEqual(resolveLaneModeState({
    carState: { useLaneLineSpeed: 50 },
    lateralPlan: { useLaneLines: true },
    controlsState: { activeLaneLine: true },
  }), {
    requested: true,
    planned: true,
    controlled: true,
    pathActive: true,
    presentation: "active",
  });
  assert.equal(deriveVehicleHudPayload({}).activeLaneLine, null);
});

test("manual laneless request wins presentation while stale services settle", () => {
  const laneMode = resolveLaneModeState({
    carState: { useLaneLineSpeed: 0 },
    lateralPlan: { useLaneLines: true },
    controlsState: { activeLaneLine: true },
  });
  assert.equal(laneMode.presentation, "laneless");
  assert.equal(laneMode.pathActive, true, "road geometry keeps following the current planner sample");
});

test("traffic light keeps an active planner state when carrotMan carries zero", () => {
  assert.equal(resolveTrafficState({
    longitudinalPlan: { trafficState: 1 },
    carrotMan: { trafficState: 0 },
  }), 1);
  assert.equal(resolveTrafficState({
    longitudinalPlan: { trafficState: 2 },
    carrotMan: { trafficState: 0 },
  }), 2);
});

test("traffic light falls back to carrotMan and rejects unknown states", () => {
  assert.equal(resolveTrafficState({
    longitudinalPlan: { trafficState: 0 },
    carrotMan: { trafficState: 1 },
  }), 1);
  assert.equal(resolveTrafficState({ carrotMan: { trafficState: 2 } }), 2);
  assert.equal(resolveTrafficState({ longitudinalPlan: { trafficState: 9 } }), 0);
  assert.equal(deriveVehicleHudPayload({
    longitudinalPlan: { trafficState: 2 },
    carrotMan: { trafficState: 0 },
  }).trafficState, 2);
});

test("LFA activity follows carControl lateral actuation before engagement fallbacks", () => {
  assert.equal(deriveVehicleHudPayload({
    carControl: { latActive: false },
    selfdriveState: { enabled: true },
  }).lfaActive, false);
  assert.equal(deriveVehicleHudPayload({
    carControl: { latActive: true },
    selfdriveState: { enabled: false },
  }).lfaActive, true);
  assert.equal(deriveVehicleHudPayload({ selfdriveState: { enabled: true } }).lfaActive, true);
});

test("set speed skips zero and sentinel values before using cluster fallbacks", () => {
  assert.equal(resolveCruiseKph({
    carState: { vCruiseCluster: 0 },
    controlsState: { vCruiseCluster: 88 },
  }), 88);
  assert.equal(resolveCruiseKph({
    carState: { vCruiseCluster: 255, vCruise: 77 },
  }), 77);
  assert.equal(resolveCruiseKph({
    carState: { cruiseState: { available: true, speedCluster: 20 } },
  }), 72);
  assert.equal(resolveCruiseKph({
    carState: { cruiseState: { available: false, speedCluster: 20 } },
  }), null);
  assert.equal(resolveCruiseKph({
    carState: { vCruiseCluster: 88, cruiseState: { available: false } },
  }), null);
});

test("cruise display gate mirrors cluster enabled and paused states", () => {
  assert.equal(isCruiseDisplayVisible({
    carState: { vCruiseCluster: 88 },
    selfdriveState: { enabled: false },
  }), false);
  assert.equal(isCruiseDisplayVisible({
    carState: { vCruiseCluster: 88 },
    selfdriveState: { enabled: true },
  }), true);
  assert.equal(isCruiseDisplayVisible({ carState: { vCruiseCluster: 88 } }), true);
});

test("cruise override is null when cruise is off or sentinel", () => {
  assert.equal(deriveCruiseOverride({ carState: { vCruiseCluster: 0 }, carrotMan: { desiredSpeed: 40 } }), null);
  assert.equal(deriveCruiseOverride({ carState: { vCruiseCluster: 255 }, carrotMan: { desiredSpeed: 40 } }), null);
  assert.equal(deriveCruiseOverride({ carrotMan: { desiredSpeed: 40 } }), null);
});

test("external navigation override shows the actual orange reason", () => {
  const out = deriveCruiseOverride({
    carState: { vCruiseCluster: 88 },
    carrotMan: { desiredSpeed: 77, desiredSource: "cam" },
  });
  assert.deepEqual(out, { kph: 77, label: "cam", mode: 4 });
});

test("vehicle CAN navigation override shows the actual lavender reason", () => {
  const cases = { hda: "cam", hda_section: "section", hda_bump: "bump", school: "school" };
  for (const [desiredSource, label] of Object.entries(cases)) {
    const out = deriveCruiseOverride({
      carState: { vCruiseCluster: 88 },
      carrotMan: { desiredSpeed: 77, desiredSource },
    });
    assert.deepEqual(out, { kph: 77, label, mode: 3 });
  }
});

test("0x4BE vehicle navigation availability does not force an auxiliary speed", () => {
  const carrotMan = { vehicleNaviActive: true, vehicleNaviSpeed: 105 };
  assert.equal(deriveCruiseOverride({
    carState: { vCruiseCluster: 105 },
    selfdriveState: { enabled: false },
    carrotMan,
  }), null);
  assert.equal(deriveCruiseOverride({ carrotMan }), null);
  assert.equal(deriveCruiseOverride({ carrotMan: { ...carrotMan, vehicleNaviActive: false } }), null);
});

test("decel override falls back to 'apply' and truncates unknown sources", () => {
  assert.equal(deriveCruiseOverride({ carState: { vCruiseCluster: 88 }, carrotMan: { desiredSpeed: 70 } }).label, "apply");
  assert.equal(
    deriveCruiseOverride({ carState: { vCruiseCluster: 88 }, carrotMan: { desiredSpeed: 70, desiredSource: "unknownsource" } }).label,
    "unknowns", // cluster: normalized[:8]
  );
  // Already-suffixed sources are normalized to the actual reason.
  assert.equal(
    deriveCruiseOverride({ carState: { vCruiseCluster: 88 }, carrotMan: { desiredSpeed: 70, desiredSource: "route:v" } }).label,
    "route",
  );
});

test("eco override (green, mode 1) wins when cruiseTarget exceeds the set speed", () => {
  const out = deriveCruiseOverride({
    carState: { vCruiseCluster: 60 },
    longitudinalPlan: { cruiseTarget: 72 },
    carrotMan: { desiredSpeed: 50 },
  });
  assert.deepEqual(out, { kph: 72, label: "eco", mode: 1 });
});

test("no override when desiredSpeed is not below the set speed", () => {
  assert.equal(deriveCruiseOverride({ carState: { vCruiseCluster: 88 }, carrotMan: { desiredSpeed: 88 } }), null);
  assert.equal(deriveCruiseOverride({ carState: { vCruiseCluster: 88 }, carrotMan: { desiredSpeed: 95 } }), null);
});

test("orange external navigation reason survives a short live or replay sample gap", () => {
  const hold = createCruiseOverrideHold();
  const orange = { kph: 70, label: "cam", mode: 4 };
  assert.deepEqual(hold.update(orange, { clockMs: 1000, clockKey: "replay:a", active: true }), orange);
  assert.deepEqual(hold.update(null, { clockMs: 3499, clockKey: "replay:a", active: true }), orange);
  assert.equal(hold.update(null, { clockMs: 3501, clockKey: "replay:a", active: true }), null);
});

test("lavender vehicle navigation reason survives a short sample gap", () => {
  const hold = createCruiseOverrideHold();
  const lavender = { kph: 70, label: "bump", mode: 3 };
  assert.deepEqual(hold.update(lavender, { clockMs: 1000, clockKey: "live", active: true }), lavender);
  assert.deepEqual(hold.update(null, { clockMs: 3499, clockKey: "live", active: true }), lavender);
  assert.equal(hold.update(null, { clockMs: 3501, clockKey: "live", active: true }), null);
});

test("orange override hold resets on seek, source clock change, or cruise off", () => {
  const orange = { kph: 70, label: "gas", mode: 2 };

  const seek = createCruiseOverrideHold();
  seek.update(orange, { clockMs: 5000, clockKey: "replay:a", active: true });
  assert.equal(seek.update(null, { clockMs: 1000, clockKey: "replay:a", active: true }), null);

  const segment = createCruiseOverrideHold();
  segment.update(orange, { clockMs: 1000, clockKey: "replay:a", active: true });
  assert.equal(segment.update(null, { clockMs: 1100, clockKey: "replay:b", active: true }), null);

  const cruise = createCruiseOverrideHold();
  cruise.update(orange, { clockMs: 1000, clockKey: "live", active: true });
  assert.equal(cruise.update(null, { clockMs: 1100, clockKey: "live", active: false }), null);
});

test("eco override replaces orange immediately and is never held", () => {
  const hold = createCruiseOverrideHold();
  const orange = { kph: 70, label: "gas", mode: 2 };
  const eco = { kph: 95, label: "eco", mode: 1 };
  hold.update(orange, { clockMs: 1000, clockKey: "live", active: true });
  assert.deepEqual(hold.update(eco, { clockMs: 1100, clockKey: "live", active: true }), eco);
  assert.equal(hold.update(null, { clockMs: 1200, clockKey: "live", active: true }), null);
});

test("navigation deceleration sources distinguish external and vehicle CAN presentation", () => {
  const cases = {
    cam: ["cam", 4],
    section: ["section", 4],
    bump: ["bump", 4],
    police: ["police", 4],
    waze: ["waze", 4],
    road: ["road", 4],
    atc: ["turn", 4],
    atc2: ["turn", 4],
    hda: ["cam", 3],
    hda_bump: ["bump", 3],
    school: ["school", 3],
    route: ["route", 4],
    gas: ["gas", 2],
    vturn: ["turn", 2],
    model: ["turn", 2],
  };
  for (const [source, [label, mode]] of Object.entries(cases)) {
    assert.deepEqual(deriveCruiseOverride({
      carState: { vCruiseCluster: 88 },
      carrotMan: { desiredSpeed: 70, desiredSource: source },
    }), { kph: 70, label, mode }, source);
  }
});

test("cruise override is hidden while cluster cruise display is off", () => {
  assert.equal(deriveCruiseOverride({
    carState: { vCruiseCluster: 88 },
    selfdriveState: { enabled: false },
    carrotMan: { desiredSpeed: 70, desiredSource: "cam" },
  }), null);
});

test("final presentation payload retains cluster-only fields", () => {
  const payload = withVehicleHudFields(
    { vEgoKph: 52, gear: "D" },
    {
      evActive: true,
      activeLaneLine: false,
      laneModeRequested: true,
      laneModePlanned: false,
      cruiseOverride: { kph: 77, label: "cam:n", mode: 2 },
    },
  );
  assert.deepEqual(payload, {
    vEgoKph: 52,
    gear: "D",
    navigationLabel: "",
    evActive: true,
    activeLaneLine: false,
    laneModeRequested: true,
    laneModePlanned: false,
    laneModePresentation: "armed",
    cruiseOverride: { kph: 77, label: "cam:n", mode: 2 },
    trafficState: 0,
    drivingMode: null,
  });
});

test("cluster-only changes produce distinct presentation signatures", () => {
  const base = { evActive: false, activeLaneLine: null, cruiseOverride: null };
  assert.notEqual(vehicleHudSignature(base), vehicleHudSignature({ ...base, evActive: true }));
  assert.notEqual(vehicleHudSignature(base), vehicleHudSignature({ ...base, activeLaneLine: false }));
  assert.notEqual(vehicleHudSignature(base), vehicleHudSignature({ ...base, laneModeRequested: true }));
  assert.notEqual(vehicleHudSignature(base), vehicleHudSignature({ ...base, laneModePlanned: true }));
  assert.notEqual(
    vehicleHudSignature(base),
    vehicleHudSignature({ ...base, cruiseOverride: { kph: 77, label: "cam:n", mode: 2 } }),
  );
  assert.notEqual(
    vehicleHudSignature(base),
    vehicleHudSignature({ ...base, drivingMode: 2 }),
  );
});

test("classic live and replay glue uses the shared fields and one lifecycle sink", () => {
  assert.match(rawSource, /CarrotHudDataBridge\?\.withVehicleHudFields\?\.\(basePayload,\s*j\)/);
  assert.match(rawSource, /CarrotHudDataBridge\?\.vehicleHudSignature\?\.\(payload\)/);
  assert.match(rawSource, /createCruiseOverrideHold\?\.\(\)/);
  assert.match(rawSource, /const trafficState = Number\(vehiclePayload\.trafficState\)/);
  assert.match(rawSource, /payload\.cruiseOverride = stabilizedHudCruiseOverride\(payload\.cruiseOverride,\s*payload\)/);
  assert.match(
    rawSource,
    /if \(window\.DriveVisionHudContent\?\.update\) window\.DriveVisionHudContent\.update\(payload\);[\s\S]*else window\.CarrotHudOverlay\?\.update\?\.\(payload\);/,
  );
});

const miniModelSource = readFileSync(new URL("../js/realtime/mini_hud_model.js", import.meta.url), "utf8");
const replaySource = readFileSync(new URL("../js/realtime/vision_replay.js", import.meta.url), "utf8");

function hudRuntime() {
  const run = { live: 1000, replay: null, timers: new Map(), hud: null, mini: null, renders: 0, liveState: {} };
  let nextTimer = 1;
  const window = {
    CarrotHudDataBridge,
    CarrotVisionSetState() {},
    CarrotVisionCompact: { HUD_SERVICES: ["carState", "carrotMan", "longitudinalPlan", "deviceState"], AR_SERVICES: ["carrotNavi"] },
    CarrotVisionReplay: { status: () => run.replay, isActive: () => run.replay?.active === true },
    CarrotLiveRuntimeState: run.liveState,
    performance: { now: () => run.live },
    setTimeout(fn, ms) { run.timers.set(nextTimer, { fn, ms, at: run.live + ms }); return nextTimer++; },
    clearTimeout(id) { run.timers.delete(id); },
    DriveVisionHudContent: { update(payload) { run.hud = payload; run.renders += 1; } },
    CarrotMiniHud: { update(model) { run.mini = model; } },
  };
  const context = vm.createContext({ window, console });
  vm.runInContext(miniModelSource, context);
  vm.runInContext(rawSource, context);
  run.raw = window.CarrotVisionRaw;
  run.advance = (ms) => {
    run.live += ms;
    for (const [id, timer] of [...run.timers]) {
      if (timer.at <= run.live) { run.timers.delete(id); timer.fn(); }
    }
  };
  run.send = (services, options = {}) => run.raw.applyCompactFrames(
    Object.entries(services).map(([service, decoded]) => ({ service, decoded })),
    { flushHud: true, render: false, ...options },
  );
  // The reason timer is one second; the value expiry timer is separate.
  run.reasonTimers = () => [...run.timers.values()].filter((timer) => timer.ms === 1000).length;
  return run;
}

const cruising = { carState: { vCruiseCluster: 80 } };
// Every deceleration source carrot-man publishes (serv/tick.rs, serv/gas.rs).
const PUBLISHED_SOURCES = [
  "atc", "atc2", "cam", "bump", "section", "police", "waze", "road",
  "hda", "hda_bump", "hda_section", "school", "vturn", "route", "gas",
];

test("a live reason disappears one second after the last carrotMan, whatever its source", () => {
  for (const desiredSource of PUBLISHED_SOURCES) {
    const run = hudRuntime();
    run.send({ ...cruising, carrotMan: { desiredSpeed: 45, desiredSource } });
    assert.equal(run.hud.cruiseOverride.kph, 45, desiredSource);
    assert.equal(run.hud.cruiseOverrideExpired, false);
    run.advance(999);
    run.send(cruising);
    assert.equal(run.hud.cruiseOverride.kph, 45);
    assert.equal(run.mini.temp.visible, true);
    run.advance(1);
    assert.equal(run.hud.cruiseOverride, null, desiredSource);
    assert.equal(run.hud.cruiseOverrideExpired, true);
    assert.equal(run.mini.temp.visible, false);
    // Other services keep arriving without reviving it.
    run.send(cruising);
    assert.equal(run.hud.cruiseOverride, null);
    run.send({ carrotMan: { desiredSpeed: 45, desiredSource } });
    assert.equal(run.hud.cruiseOverride.kph, 45);
  }
});

test("each new live packet replaces the previous timer and a released reason leaves none", () => {
  const run = hudRuntime();
  const hda = { desiredSpeed: 45, desiredSource: "hda", decelProvider: "hda" };
  run.send({ ...cruising, carrotMan: hda });
  assert.equal(run.hud.cruiseOverride.label, "HDA cam");
  for (let packet = 0; packet < 30; packet += 1) {
    run.advance(50);
    run.send({ carrotMan: hda });
    assert.equal(run.reasonTimers(), 1);
  }
  assert.equal(run.hud.cruiseOverride.label, "HDA cam");
  run.send({ carrotMan: { desiredSpeed: 250, desiredSource: "none" } });
  assert.equal(run.reasonTimers(), 0);
  // Packets still flow, so the existing short hold and grey last value apply.
  assert.equal(run.hud.cruiseOverrideExpired, false);
});

test("eco comes from the planner and outlives a silent carrotMan", () => {
  const run = hudRuntime();
  run.send({ ...cruising, carrotMan: { desiredSpeed: 45, desiredSource: "cam" }, longitudinalPlan: { cruiseTarget: 90 } });
  assert.equal(run.hud.cruiseOverride.label, "eco");
  for (let tick = 0; tick < 10; tick += 1) {
    run.advance(500);
    run.send({ ...cruising, longitudinalPlan: { cruiseTarget: 90 } });
  }
  assert.equal(run.hud.cruiseOverride.label, "eco");
});

test("a replay ages reasons on media time: a pause keeps them, playing past a gap ends them", () => {
  const run = hudRuntime();
  run.send({ ...cruising, carrotMan: { desiredSpeed: 40, desiredSource: "vturn" } });
  assert.equal(run.reasonTimers(), 1);
  run.raw.clearState({ render: false, reason: "replay starting" });
  assert.equal(run.timers.size, 0, "starting a replay cancels the live timer");

  run.replay = { active: true, route: "a", segment: "1", currentTime: 5 };
  run.send({ ...cruising, carrotMan: { desiredSpeed: 40, desiredSource: "vturn" } }, { carrotManTimeMs: 5000 });
  assert.equal(run.timers.size, 0, "a replay needs no wall-clock timer");
  run.advance(60000);
  assert.equal(run.raw.expireReplayDecelReason(5000), false);
  assert.equal(run.hud.cruiseOverride.label, "turn");
  run.replay.currentTime = 5.999;
  assert.equal(run.raw.expireReplayDecelReason(5999), false);
  run.replay.currentTime = 6;
  assert.equal(run.raw.expireReplayDecelReason(6000), true);
  assert.equal(run.hud.cruiseOverride, null);
  const renders = run.renders;
  assert.equal(run.raw.expireReplayDecelReason(6033), false);
  assert.equal(run.renders, renders);
});

test("replay jumps and rewinds judge the restored sample by when it was recorded", () => {
  const run = hudRuntime();
  const seek = (seconds, services, carrotManTimeMs) => {
    run.replay = { active: true, route: "a", segment: "1", currentTime: seconds };
    run.raw.clearState({ render: false, reason: "replay seek" });
    run.send(services, { resetHud: true, carrotManTimeMs });
    run.raw.expireReplayDecelReason(seconds * 1000);
  };
  seek(8, { ...cruising, carrotMan: { desiredSpeed: 40, desiredSource: "route" } }, 7950);
  assert.equal(run.hud.cruiseOverride.label, "route");
  seek(20, { ...cruising, carrotMan: { desiredSpeed: 40, desiredSource: "route" } }, 8000);
  assert.equal(run.hud.cruiseOverride, null, "a sample 12 s older than the target is history");
  assert.equal(run.mini.temp.visible, false);
  seek(8.01, { ...cruising, carrotMan: { desiredSpeed: 40, desiredSource: "route" } }, 8000);
  assert.equal(run.hud.cruiseOverride.label, "route", "rewinding brings the reason back");
  seek(0, {}, undefined);
  assert.equal(run.hud.cruiseOverride, null);
  assert.equal(run.hud.cruiseOverrideExpired, true);
  assert.equal(run.mini.temp.visible, false);
  run.replay = { active: true, route: "a", segment: "2", currentTime: 0.1 };
  run.send(cruising);
  assert.equal(run.hud.cruiseOverrideExpired, true, "another segment does not inherit the reason");
});

test("replay passes record times and clears the HUD on every seek", () => {
  assert.match(replaySource, /if \(frame\.service === "carrotMan"\) carrotManTimeMs = record\.timeMs;/);
  assert.match(replaySource, /if \(latestByService\.size \|\| reset\)/);
  assert.match(replaySource, /expireReplayDecelReason\?\.\(targetMs\)/);
});

const driving = {
  carState: { vEgoCluster: 20, vCruiseCluster: 80, gearShifter: "drive", gearStep: 5 },
  deviceState: { memoryUsagePercent: 40, cpuTempC: [50] },
  carrotMan: { nRoadLimitSpeed: 60 },
};

test("live values are blanked when no new sample arrives for three seconds", () => {
  const run = hudRuntime();
  run.liveState.services = { carrotMan: { nRoadLimitSpeed: 60, xSpdType: 1, xSpdDist: 300 }, deviceState: { cpuTempC: [50] } };
  run.send(driving);
  assert.equal(Math.round(run.hud.vEgoKph), 72);
  assert.equal(run.mini.speed, "72");
  run.advance(2999);
  assert.equal(Math.round(run.hud.vEgoKph), 72, "a short drop keeps the last value");
  run.advance(1);
  assert.equal(run.hud.vEgoKph, null);
  assert.equal(run.hud.vSetKph, null);
  assert.equal(run.hud.speedLimitKph, null);
  assert.equal(run.hud.gear, null);
  assert.equal(run.mini.speed, "--");
  assert.equal(run.mini.setSpeed, "--");
  assert.equal(run.mini.roadLimit, "--", "the poll's older copy must not bring the value back");
  assert.equal(run.mini.alert.visible, false);
  run.send(driving);
  assert.equal(Math.round(run.hud.vEgoKph), 72, "the next sample shows again");
  assert.equal(run.mini.roadLimit, "60");
});

test("only the service that stopped is blanked", () => {
  const run = hudRuntime();
  run.send(driving);
  for (let tick = 0; tick < 7; tick += 1) {
    run.advance(500);
    run.send({ deviceState: driving.deviceState });
  }
  assert.equal(run.hud.vEgoKph, null);
  assert.equal(run.hud.memPct, 40);
});

test("a steady stream never blanks and a paused replay keeps its values", () => {
  const run = hudRuntime();
  for (let tick = 0; tick < 40; tick += 1) {
    run.send(driving);
    run.advance(250);
    assert.equal(Math.round(run.hud.vEgoKph), 72);
  }
  const replay = hudRuntime();
  replay.replay = { active: true, currentTime: 5, route: "r", segment: "0" };
  replay.send(driving);
  replay.advance(60000);
  assert.equal(Math.round(replay.hud.vEgoKph), 72);
});
