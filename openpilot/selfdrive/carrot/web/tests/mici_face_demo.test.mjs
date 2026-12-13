import test from "node:test";
import assert from "node:assert/strict";
import {
  FACE_DEMO_ACTIONS,
  FACE_DEMO_CATEGORIES,
  FACE_DEMO_ENDPOINT,
  isToolsPageActive,
  sendFaceDemoAction,
} from "../src/features/tools/mici_face_demo.js";

test("face demo catalog exposes all 28 expression actions across 7 categories with durations", () => {
  assert.equal(FACE_DEMO_CATEGORIES.length, 7);
  assert.equal(FACE_DEMO_ACTIONS.length, 28);
  for (const cat of FACE_DEMO_CATEGORIES) {
    for (const item of cat.items) {
      assert.equal(typeof item.durationMs, "number");
      assert.ok(item.durationMs >= 1500 && item.durationMs <= 6000);
    }
  }
  const expected = [
    "greet_morning",
    "greet_day",
    "greet_evening",
    "greet_night",
    "tap_wink",
    "tap_smile",
    "tap_surprise",
    "tap_tilt",
    "tap_blink2",
    "tap_shy",
    "pet_hold",
    "tickle",
    "drive_30m",
    "drive_90m",
    "pdw_1",
    "pdw_2",
    "pdw_3",
    "pdw_relief",
    "eye_driver",
    "eye_passenger",
    "eye_both_alt",
    "eye_both_shy",
    "eye_both_blink2",
    "tunnel_day_in",
    "tunnel_day_out",
    "tunnel_night_in",
    "tunnel_night_out",
    "park_sleep_wake",
  ];
  assert.deepEqual([...FACE_DEMO_ACTIONS], expected);
});

test("isToolsPageActive inspects #pageTools visibility without relying on globalThis.CURRENT_PAGE", () => {
  const hiddenDoc = {
    getElementById: (id) => (id === "pageTools" ? { hidden: true, style: { display: "none" } } : null),
  };
  const visibleDoc = {
    getElementById: (id) => (id === "pageTools" ? { hidden: false, style: { display: "block" } } : null),
  };
  assert.equal(isToolsPageActive(hiddenDoc), false);
  assert.equal(isToolsPageActive(visibleDoc), true);
});

test("sendFaceDemoAction posts JSON to /api/mici_face_demo and returns ok", async () => {
  let captured = null;
  const fetchImpl = async (url, init) => {
    captured = { url, init };
    return {
      ok: true,
      status: 200,
      async json() {
        return { ok: true, action: "tap_wink", seq: 1, ts: 1234 };
      },
    };
  };

  const result = await sendFaceDemoAction("tap_wink", { fetchImpl });
  assert.equal(result.ok, true);
  assert.equal(result.onroad, false);
  assert.equal(captured.url, FACE_DEMO_ENDPOINT);
  assert.equal(captured.init.method, "POST");
  assert.deepEqual(JSON.parse(captured.init.body), { action: "tap_wink" });
});

test("sendFaceDemoAction surfaces 409 onroad conflict cleanly", async () => {
  const fetchImpl = async () => ({
    ok: false,
    status: 409,
    async json() {
      return { ok: false, error: "onroad" };
    },
  });

  const result = await sendFaceDemoAction("pdw_3", { fetchImpl });
  assert.equal(result.ok, false);
  assert.equal(result.onroad, true);
  assert.equal(result.status, 409);
  assert.equal(result.error, "onroad");
});
