import test from "node:test";
import assert from "node:assert/strict";
import { readFileSync } from "node:fs";
import {
  FACE_DEMO_ACTIONS,
  FACE_DEMO_CATEGORIES,
  FACE_DEMO_ENDPOINT,
  isToolsPageActive,
  mountFaceDemo,
  sendFaceDemoAction,
} from "../src/features/tools/mici_face_demo.js";

const repoFile = (path) => readFileSync(new URL(`../../../../../${path}`, import.meta.url), "utf8");

test("face demo catalog has unique labelled actions with durations in every category", () => {
  assert.deepEqual(
    FACE_DEMO_CATEGORIES.map((category) => category.id),
    ["arrival", "greeting", "tap", "touch", "drive_break", "pdw", "gaze", "env", "speed", "driving",
      "stopping", "monitor", "safety", "traffic", "control", "parking", "system", "hud"]
  );
  assert.equal(FACE_DEMO_ACTIONS.length, 122);
  assert.equal(new Set(FACE_DEMO_ACTIONS).size, FACE_DEMO_ACTIONS.length);
  for (const { items } of FACE_DEMO_CATEGORIES) {
    for (const item of items) {
      assert.ok(item.label);
      const maxMs = { boot: 8000, stop_doze: 16200, pdw_around: 8200, pdw_boxed: 6200, pdw_park: 6600, bored_sour: 7200, bored_nod: 7200, bored_blank: 7200, soft_smile: 7200, bsd_long: 22200 }[item.action] ?? 6000;
      assert.ok(item.durationMs >= 1500 && item.durationMs <= maxMs, item.action);
    }
  }
});

test("the device plays exactly the actions that have buttons, and the server lets their ids through", () => {
  const player = repoFile("rust/crates/ui-application/src/mici/onroad/face/demo.rs");
  const played = [...player.matchAll(/"(\w+)" => Some\(Self::/g)].map((match) => match[1]);
  const sorted = (list) => [...list].sort();
  assert.deepEqual(sorted(played), sorted(FACE_DEMO_ACTIONS));
  assert.ok(!played.includes("stop"), "stop is reserved for ending the demo");
  const hud = repoFile("rust/crates/ui-application/src/mici/onroad/face/tests/hud.rs");
  const demos = hud.match(/const DEMOS:[^=]+= \[([\s\S]*?)\];/)[1];
  assert.deepEqual(sorted([...demos.matchAll(/"(\w+)"/g)].map((match) => match[1])), sorted(played));
  for (const action of ["stop", ...FACE_DEMO_ACTIONS]) assert.match(action, /^[a-z0-9_]{1,32}$/);
});

/** Just enough DOM for the card: ids, attributes, classes and click handlers. */
function fakeCard() {
  const element = (extra = {}) => {
    const attributes = {};
    const classes = new Set();
    const handlers = [];
    return {
      dataset: {},
      hidden: false,
      setAttribute: (name, value) => { attributes[name] = value; },
      getAttribute: (name) => attributes[name],
      classList: {
        toggle: (name, on) => (on ? classes.add(name) : classes.delete(name)),
        contains: (name) => classes.has(name),
      },
      addEventListener: (name, handler) => name === "click" && handlers.push(handler),
      click: () => handlers.forEach((handler) => handler({ target: null })),
      ...extra,
    };
  };
  const nodes = {
    "#btnMiciFaceDemoToggle": element(),
    "#miciFaceDemoBody": element({ hidden: true }),
    "#btnMiciFaceDemoStop": element(),
    "#miciFaceDemoOnroadNotice": element(),
    "#miciFaceDemoStatus": element(),
  };
  const chips = ["tap_wink", "wifi_search"].map((action) => element({ dataset: { faceDemoAction: action }, disabled: false }));
  const root = element({
    querySelector: (selector) => nodes[selector],
    querySelectorAll: () => chips,
  });
  return { root, chips, notice: nodes["#miciFaceDemoOnroadNotice"], toggle: nodes["#btnMiciFaceDemoToggle"], body: nodes["#miciFaceDemoBody"] };
}

test("the card starts folded and one tap on its header opens and closes it", () => {
  const { root, toggle, body } = fakeCard();
  mountFaceDemo(root, { document: {}, window: {}, bulkGetImpl: async () => ({ IsOnroad: "0" }) });
  assert.match(root.innerHTML, /id="btnMiciFaceDemoToggle"[^>]*aria-expanded="false" aria-controls="miciFaceDemoBody"/);
  assert.match(root.innerHTML, /id="miciFaceDemoBody"[^>]*hidden/);

  toggle.click();
  assert.equal(body.hidden, false);
  assert.equal(toggle.getAttribute("aria-expanded"), "true");
  assert.equal(root.classList.contains("is-open"), true);

  toggle.click();
  assert.equal(body.hidden, true);
  assert.equal(toggle.getAttribute("aria-expanded"), "false");
  assert.equal(root.classList.contains("is-open"), false);
});

/** Timers that run only when the test says so. */
function fakeTimers() {
  const pending = new Map();
  let id = 0;
  return {
    pending,
    setTimeoutImpl: (run, ms) => { pending.set(++id, { run, ms }); return id; },
    clearTimeoutImpl: (key) => pending.delete(key),
    async fire() {
      const [[key, { run }]] = pending;
      pending.delete(key);
      await run();
    },
  };
}

const toolsPage = () => {
  const page = { hidden: false, style: {} };
  return { page, hidden: false, getElementById: (id) => (id === "pageTools" ? page : null) };
};
const refuse = async () => ({ ok: false, status: 409, json: async () => ({ ok: false, error: "onroad" }) });

test("an open card unlocks by itself once the car is offroad after a 409", async () => {
  const { root, chips, notice, toggle } = fakeCard();
  const timers = fakeTimers();
  let isOnroad = "0";
  const card = mountFaceDemo(root, {
    ...timers, document: toolsPage(), window: {}, fetchImpl: refuse,
    bulkGetImpl: async () => ({ IsOnroad: isOnroad }),
  });
  toggle.click();
  await card.refreshOnroad();
  assert.equal(timers.pending.size, 0, "nothing to look for while offroad");

  isOnroad = "1";
  await card.trigger("tap_wink");
  assert.equal(card.isOnroad(), true);
  assert.ok(chips.every((chip) => chip.disabled));
  assert.deepEqual([...timers.pending.values()].map(({ ms }) => ms), [3000]);

  await timers.fire();
  assert.equal(card.isOnroad(), true, "still driving");
  assert.equal(timers.pending.size, 1, "exactly one look pending");

  isOnroad = "0";
  await timers.fire();
  assert.equal(card.isOnroad(), false);
  assert.equal(notice.hidden, true);
  assert.ok(chips.every((chip) => !chip.disabled));
  assert.equal(timers.pending.size, 0);
});

test("a card that cannot read the drive state unlocks after the cooldown and the server decides again", async () => {
  const { root, chips, toggle } = fakeCard();
  const timers = fakeTimers();
  const card = mountFaceDemo(root, {
    ...timers, document: toolsPage(), window: {}, fetchImpl: refuse,
    bulkGetImpl: async () => { throw new Error("offline"); },
  });
  toggle.click();
  await card.trigger("tap_wink");
  await card.refreshOnroad();
  assert.equal(card.isOnroad(), true, "an ordinary refresh keeps the lock");
  await timers.fire();
  assert.ok(chips.every((chip) => !chip.disabled));
  await card.trigger("tap_wink");
  assert.equal(card.isOnroad(), true, "refused again while driving");
});

test("a folded or hidden card does not keep polling", async () => {
  const { root, toggle } = fakeCard();
  const timers = fakeTimers();
  const doc = toolsPage();
  const card = mountFaceDemo(root, {
    ...timers, document: doc, window: {}, fetchImpl: refuse, bulkGetImpl: async () => ({ IsOnroad: "1" }),
  });
  await card.refreshOnroad();
  assert.equal(timers.pending.size, 0, "folded");
  toggle.click();
  await card.refreshOnroad();
  assert.equal(timers.pending.size, 1);
  toggle.click();
  assert.equal(timers.pending.size, 0, "folded again");
  toggle.click();
  await card.refreshOnroad();
  doc.page.hidden = true;
  await timers.fire();
  assert.equal(timers.pending.size, 0, "another page");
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
