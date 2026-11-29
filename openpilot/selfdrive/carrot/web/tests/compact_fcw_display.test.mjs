import assert from "node:assert/strict";
import fs from "node:fs";
import path from "node:path";
import test from "node:test";
import vm from "node:vm";
import { fileURLToPath } from "node:url";

const webRoot = path.resolve(path.dirname(fileURLToPath(import.meta.url)), "..");
const compactSrc = fs.readFileSync(path.join(webRoot, "js", "realtime", "vision_compact.js"), "utf8");
const visionRawSrc = fs.readFileSync(path.join(webRoot, "js", "realtime", "vision_raw.js"), "utf8");
const homeDriveSrc = fs.readFileSync(path.join(webRoot, "js", "realtime", "home_drive.js"), "utf8");

function loadCompactDecoder() {
  const sandbox = { window: {}, TextDecoder };
  vm.runInNewContext(compactSrc, sandbox);
  return sandbox.window.CarrotVisionCompact;
}

function extractFunction(source, name) {
  const idx = source.indexOf(`function ${name}(`);
  assert.notEqual(idx, -1, `missing function ${name}`);
  const open = source.indexOf("{", idx);
  let depth = 0;
  for (let i = open; i < source.length; i += 1) {
    if (source[i] === "{") depth += 1;
    if (source[i] === "}") depth -= 1;
    if (depth === 0) return source.slice(idx, i + 1);
  }
  assert.fail(`unterminated function ${name}`);
}

function loadSyncCompactFcw(hudState, overlayState) {
  const fnSrc = extractFunction(visionRawSrc, "syncCompactFcwState");
  const sandbox = {
    RAW_HUD_STATE: hudState,
    RAW_OVERLAY_STATE: overlayState,
  };
  vm.runInNewContext(`${fnSrc}; this.sync = syncCompactFcwState;`, sandbox);
  return sandbox.sync;
}

function loadResolveOnroadAlertState() {
  const fnSrc = extractFunction(homeDriveSrc, "resolveOnroadAlertState");
  const sandbox = {
    ALERT_SIZE_NONE: 0,
    ALERT_SIZE_FULL: 3,
    ALERT_STATUS_NORMAL: 0,
    ALERT_STATUS_CRITICAL: 2,
    finiteNumber: (v, d) => (Number.isFinite(Number(v)) ? Number(v) : d),
    getUIText: (_k, fallback) => fallback,
  };
  vm.runInNewContext(`${fnSrc}; this.resolve = resolveOnroadAlertState;`, sandbox);
  return sandbox.resolve;
}

function buildCompactFrame(serviceId, payloadBytes) {
  const buf = new ArrayBuffer(8 + payloadBytes.length);
  const view = new DataView(buf);
  // Magic "CVS1" (0x43 0x56 0x53 0x31), serviceId, flags=0, seq=1
  view.setUint8(0, 0x43);
  view.setUint8(1, 0x56);
  view.setUint8(2, 0x53);
  view.setUint8(3, 0x31);
  view.setUint8(4, serviceId);
  view.setUint8(5, 0);
  view.setUint16(6, 1, true);
  new Uint8Array(buf, 8).set(payloadBytes);
  return buf;
}

test("compact_state FCW display pipeline activates and clears for planner FCW and stockFcw", () => {
  const decoder = loadCompactDecoder();
  // longitudinalPlan payload: 3 empty f32list (6B) + 2 f32 (8B) + 3 i32 (12B) + 1 u8 (1B) + 1 f32 (4B) + 1 bool (1B) = 32B
  const lpBytesOn = new Uint8Array(32);
  lpBytesOn[31] = 1;
  const lpBytesOff = new Uint8Array(32);
  lpBytesOff[31] = 0;

  // carState payload: 68 bytes fixed (76B frame - 8B header), last byte = stockFcw
  const csBytesOn = new Uint8Array(68);
  csBytesOn[67] = 1;
  const csBytesOff = new Uint8Array(68);
  csBytesOff[67] = 0;

  const decodedLpOn = decoder.decodeFrame(buildCompactFrame(8, lpBytesOn));
  const decodedLpOff = decoder.decodeFrame(buildCompactFrame(8, lpBytesOff));
  const decodedCsOn = decoder.decodeFrame(buildCompactFrame(1, csBytesOn));
  const decodedCsOff = decoder.decodeFrame(buildCompactFrame(1, csBytesOff));

  assert.equal(decodedLpOn.decoded.fcw, true);
  assert.equal(decodedLpOff.decoded.fcw, false);
  assert.equal(decodedCsOn.decoded.stockFcw, true);
  assert.equal(decodedCsOff.decoded.stockFcw, false);

  const hudState = {
    selfdriveState: { alertSize: 0, alertStatus: 0, alertType: "", alertText1: "", alertText2: "" },
    longitudinalPlan: decodedLpOff.decoded,
    carState: decodedCsOff.decoded,
  };
  const overlayState = {
    radarState: { leadOne: { status: true, fcw: false } },
  };
  const syncFcw = loadSyncCompactFcw(hudState, overlayState);
  const resolveAlert = loadResolveOnroadAlertState();

  // 1. Planner FCW ON
  hudState.longitudinalPlan = decodedLpOn.decoded;
  assert.equal(syncFcw(), true);
  assert.equal(overlayState.radarState.leadOne.fcw, true);
  const alertPlanner = resolveAlert(hudState.selfdriveState, hudState.longitudinalPlan, hudState.carState);
  assert.equal(alertPlanner.active, true);
  assert.equal(alertPlanner.alertType, "fcw");
  assert.equal(alertPlanner.alertStatus, 2);

  // 2. Planner FCW OFF, Stock FCW ON
  hudState.longitudinalPlan = decodedLpOff.decoded;
  hudState.carState = decodedCsOn.decoded;
  assert.equal(syncFcw(), true);
  assert.equal(overlayState.radarState.leadOne.fcw, true);
  const alertStock = resolveAlert(hudState.selfdriveState, hudState.longitudinalPlan, hudState.carState);
  assert.equal(alertStock.active, true);
  assert.equal(alertStock.alertType, "stockFcw");
  assert.equal(alertStock.alertStatus, 2);

  // 3. Both OFF -> leadOne.fcw clears and alert hides
  hudState.carState = decodedCsOff.decoded;
  assert.equal(syncFcw(), false);
  assert.equal(overlayState.radarState.leadOne.fcw, false);
  const alertCleared = resolveAlert(hudState.selfdriveState, hudState.longitudinalPlan, hudState.carState);
  assert.equal(alertCleared.active, false);
});
