import assert from "node:assert/strict";
import { readFileSync } from "node:fs";
import { runInNewContext } from "node:vm";
import test from "node:test";

const source = readFileSync(new URL("../src/entries/nordic.js", import.meta.url), "utf8");
const refreshSource = source.slice(source.indexOf("const networkRetryDelays"), source.indexOf("const themeMode"));
const navSource = source.slice(source.indexOf('document.addEventListener("visibilitychange"'), source.indexOf("let nordicRecentTimer"));
const connected = ssid => ({ wifi: [{ connected: false, ssid: "Other" }, { connected: true, ssid }] });
const flush = () => new Promise(resolve => setImmediate(resolve));

function fixture({ scan, info = async () => ({}), git = async () => {} }) {
  const fields = new Map();
  const timers = new Map();
  const handlers = {};
  const listen = (event, callback) => { handlers[event] = callback; };
  const context = {
    CURRENT_PAGE: "tools", nordicHomeTimer: null, nordicSummaryController: null,
    profileReturnScroll: 0, profilesHeader: {}, reportNordicError: assert.fail,
    window: { addEventListener: listen, CarrotToolsRuntime: { refreshGitPullStatus: git } },
    document: { hidden: false, addEventListener: listen },
    getUIText: (key, fallback) => fallback,
    setText: (id, value) => fields.set(id, value),
    async getJson(url) {
      if (url === "/api/device_network") return { network: await scan() };
      if (url === "/api/tools/device_info") return { info: await info() };
      assert.equal(url, "/api/road-viewer/status");
      return { state: "connected" };
    },
    bulkGet: async () => ({ GitBranch: "main", GitCommit: "fd73cfe7fbc7" }),
    setTimeout(fn, delay) { timers.set(fn, delay); return fn; },
    clearTimeout: id => timers.delete(id), clearInterval() {},
  };
  runInNewContext(refreshSource + navSource, context);
  return {
    fields, context, timers, handlers, label: () => fields.get("deviceNetwork"),
    page(name) { context.CURRENT_PAGE = name; handlers["carrot:pagechange"](); },
    async tick(delay) {
      assert.equal(timers.size, 1);
      const [[fn, actual]] = timers;
      assert.equal(actual, delay);
      timers.delete(fn);
      await fn();
    },
  };
}

test("Wi-Fi paints before pending git and device info, and survives late empty modem info", async () => {
  const device = Promise.withResolvers();
  const f = fixture({ scan: () => connected("Car"), info: () => device.promise, git: () => new Promise(() => {}) });
  f.page("tools");
  await flush();
  assert.equal(f.label(), "Wi-Fi · Car");
  assert.equal(f.fields.get("deviceVersion"), "main · fd73cfe7");
  assert.equal(f.fields.get("deviceRvStatus"), "connected");
  device.resolve({});
  await flush();
  assert.equal(f.label(), "Wi-Fi · Car");
  assert.equal(f.timers.size, 0);
});

test("first scan still pending retries automatically", async () => {
  let scan = { ready: false, wifi: [] };
  const f = fixture({ scan: () => scan });
  f.page("tools");
  await flush();
  assert.equal(f.label(), "Loading…");
  scan = connected("New");
  await f.tick(2000);
  assert.equal(f.label(), "Wi-Fi · New");
  assert.equal(f.timers.size, 0);
});

test("older server without readiness flags displays its result without polling", async () => {
  const f = fixture({ scan: () => ({ wifi: [] }) });
  f.page("tools");
  await flush();
  assert.equal(f.label(), "Unavailable");
  assert.equal(f.timers.size, 0);
});

test("confirmed disconnect clears the previous SSID immediately and accepts late modem info", async () => {
  let scan = connected("Previous");
  const device = Promise.withResolvers();
  const f = fixture({ scan: () => scan, info: () => device.promise });
  f.page("tools");
  await flush();
  assert.equal(f.label(), "Wi-Fi · Previous");
  f.page("about");
  scan = { ready: true, scan_failed: false, wifi: [] };
  f.page("tools");
  await flush();
  assert.equal(f.label(), "Unavailable");
  assert.equal(f.timers.size, 0);
  device.resolve({ connectivity: { technology: "LTE" } });
  await flush();
  assert.equal(f.label(), "LTE");
  assert.equal(f.timers.size, 0);
});

test("leaving cancels a timer and obsolete responses cannot repaint or schedule another retry", async () => {
  let scan = { ready: false, wifi: [] };
  const f = fixture({ scan: () => scan });
  f.page("tools");
  await flush();
  f.page("about");
  assert.equal(f.timers.size, 0);
  const old = Promise.withResolvers();
  scan = old.promise;
  f.page("tools");
  f.page("about");
  scan = connected("Latest");
  f.page("tools");
  await flush();
  old.resolve({ wifi: [] });
  await flush();
  assert.equal(f.label(), "Wi-Fi · Latest");
  assert.equal(f.timers.size, 0);
  f.page("about");
  f.page("tools");
  assert.equal(f.label(), "Wi-Fi · Latest");
});

test("hidden document pauses retries, becoming visible reads again", async () => {
  const f = fixture({ scan: () => ({ ready: false, wifi: [] }) });
  f.page("tools");
  await flush();
  f.context.document.hidden = true;
  f.handlers.visibilitychange();
  assert.equal(f.timers.size, 0);
  f.context.document.hidden = false;
  f.handlers.visibilitychange();
  await flush();
  assert.equal(f.timers.size, 1);
});

for (const [name, scan, connectivity, expected] of [
  ["initializing", () => ({ ready: false, wifi: [] }), {}, "Unavailable"],
  ["HTTP error", () => { throw Error("offline"); }, {}, "Failed to load device information."],
  ["scan error", () => ({ wifi: [], scan_failed: true }), {}, "Failed to load device information."],
  ["modem fallback", () => ({ ready: false, wifi: [] }), { technology: "LTE", state: "registered" }, "LTE · registered"],
  ["modem on HTTP error", () => { throw Error("offline"); }, { state: "registered" }, "registered"],
]) {
  test(name + " after three bounded retries", async () => {
    const f = fixture({ scan, info: () => ({ connectivity }) });
    f.page("tools");
    await flush();
    if (connectivity.state) assert.equal(f.label(), expected);
    for (const delay of [2000, 5000, 15000]) await f.tick(delay);
    assert.equal(f.label(), expected);
    assert.equal(f.timers.size, 0);
  });
}

test("connected Wi-Fi with missing SSID still takes precedence over modem", async () => {
  const f = fixture({ scan: () => connected(""), info: () => ({ connectivity: { technology: "LTE" } }) });
  f.page("tools");
  await flush();
  assert.equal(f.label(), "Wi-Fi");
});

test("re-entry preserves the last SSID and marks a persistent read error", async () => {
  let online = true;
  const f = fixture({ scan() {
    if (!online) throw Error("offline");
    return connected("Last");
  } });
  f.page("tools");
  await flush();
  f.page("about");
  online = false;
  f.page("tools");
  await flush();
  assert.equal(f.label(), "Wi-Fi · Last");
  for (const delay of [2000, 5000, 15000]) await f.tick(delay);
  assert.equal(f.label(), "Wi-Fi · Last · Error");
});
