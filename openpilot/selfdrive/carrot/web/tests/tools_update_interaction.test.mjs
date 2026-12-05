import assert from "node:assert/strict";
import { readdirSync, readFileSync } from "node:fs";
import test from "node:test";

const read = path => readFileSync(new URL(path, import.meta.url), "utf8");
const runtime = read("../src/features/tools/runtime.js");
const nordic = read("../src/entries/nordic.js");
const runSource = (source, start, end) => source.slice(source.indexOf(start), source.indexOf(end, source.indexOf(start)));
const text = (key, fallback) => fallback || key;
const current = { available: true, state: "ok", behind: 0, head: "old", staged_update: { ready: false } };
const staged = { ...current, behind: 1, staged_update: { ready: true, from_commit: "old", target_commit: "new" } };

function buildRuntime({
  getJson, appConfirm = async () => true, runTool = async (_action, _payload, options) => options.onStarted(),
  showError = () => {}, showToast = () => {}, autoUpdate = () => false, missingApply = false,
}) {
  const timers = new Map();
  const nodes = new Map();
  const document = { getElementById(id) {
    if (missingApply && id === "btnUpdateReboot") return null;
    if (!nodes.has(id)) {
      nodes.set(id, {
        dataset: {}, classList: { toggle() {} },
        setAttribute(name, value) { this[name] = value; },
        removeAttribute(name) { delete this[name]; },
      });
    }
    return nodes.get(id);
  } };
  const statusSource = runSource(runtime, "function renderGitPullStatus(", "function startGitPullStatusPolling(");
  const rebootSource = runSource(runtime, '  bindOnce("btnUpdateReboot",', '  bindOnce("btnGitSync",');
  const bindings = {};
  const names = ["document", "getUIText", "getJson", "hasFreshPageData", "handleWebAutoUpdateStatus",
    "bindOnce", "appConfirm", "runTool", "showError", "showAppToast",
    "setTimeout", "clearTimeout"];
  const create = new Function(...names, `
    let gitPullStatus = null, gitPullStatusRevision = 0, gitPullStatusLoadedAt = 0;
    let gitPullStatusPromise = null, manualGitCheckPromise = null, updateRestart = null;
    ${runSource(runtime, "const UPDATE_RESTART_TIMEOUT_MS", "const TOOLS_NOTIFICATION_MAX_ENTRIES")}
    ${statusSource}
    ${runSource(runtime, "function isToolJobConnectionLoss(", "async function runToolNow(")}
    ${rebootSource}
    return {checkForGitUpdate, refreshGitPullStatus, updateView: () => gitUpdateView(gitPullStatus, updateRestart)};
  `);
  const result = create(document, text, getJson, (time, ttl) => Date.now() - time < ttl, autoUpdate,
    (id, handler) => { bindings[id] = handler; }, appConfirm, runTool, showError, showToast,
    (callback, delay) => { timers.set(callback, delay); return callback; },
    callback => timers.delete(callback));
  return { ...result, node: id => document.getElementById(id), reboot: bindings.btnUpdateReboot, timers };
}

function assertHoverRulesGated(source, name) {
  const css = source.replace(/\/\*[\s\S]*?\*\/|"(?:\\.|[^"\\])*"|'(?:\\.|[^'\\])*'/g, "");
  const stack = [];
  for (const [, rawPrelude, brace] of css.matchAll(/([^{}]*)([{}])/g)) {
    if (brace === "}") {
      stack.pop();
      continue;
    }
    const prelude = rawPrelude.split(";").at(-1).trim();
    if (/:hover\b/.test(prelude)) {
      assert.ok(stack.includes("@media (hover: hover) and (pointer: fine)"), `${name}: ${prelude}`);
    }
    stack.push(prelude);
  }
}

test("web action hover always requires hover and a fine pointer, including inline CSS", () => {
  for (const folder of ["../css/", "../src/"]) {
    const root = new URL(folder, import.meta.url);
    for (const name of readdirSync(root, { recursive: true })) {
      if (!name.endsWith(".css") || /^(generated|vendor)\//.test(name)) continue;
      assertHoverRulesGated(readFileSync(new URL(name, root), "utf8"), name);
    }
  }
  for (const name of readdirSync(new URL("../", import.meta.url)).filter(name => name.endsWith(".html"))) {
    const html = read(`../${name}`);
    for (const [, css] of html.matchAll(/<style\b[^>]*>([\s\S]*?)<\/style>/gi)) assertHoverRulesGated(css, name);
  }
});

test("manual check bypasses a warm cache and background refresh joins it", async () => {
  const requests = [];
  let resolveForced;
  const api = buildRuntime({ getJson: url => {
    requests.push(url);
    return url.endsWith("force=1") ? new Promise(resolve => { resolveForced = resolve; }) : Promise.resolve(current);
  } });
  await api.refreshGitPullStatus();
  await api.refreshGitPullStatus();
  const manual = api.checkForGitUpdate();
  const background = api.refreshGitPullStatus({ force: true });
  assert.equal(api.checkForGitUpdate(), manual);
  assert.deepEqual(requests, ["/api/tools/git_status", "/api/tools/git_status?force=1"]);
  resolveForced(current);
  assert.deepEqual(await Promise.all([manual, background]), [current, current]);
});

test("latest update check shows progress, feedback and restores the button", async () => {
  let resolve;
  const button = { id: "nordicDeviceUpdate", setAttribute(name, value) { this[name] = value; },
    removeAttribute(name) { delete this[name]; } };
  const toasts = [];
  const api = buildRuntime({
    getJson: () => new Promise(done => { resolve = done; }),
    showToast: message => toasts.push(message),
  });
  const window = { CarrotToolsRuntime: { checkForGitUpdate: api.checkForGitUpdate, get updateView() { return api.updateView(); } } };
  const check = new Function("window", "document", "CURRENT_PAGE", "nordicText",
    `${runSource(nordic, "async function checkNordicUpdate(", 'document.getElementById("nordicHomeRvAction")')}
    return checkNordicUpdate;`)(window, { getElementById: () => null }, "tools", key => key);
  const pending = check({ currentTarget: button });
  assert.equal(button.disabled, true);
  assert.equal(button["aria-busy"], "true");
  assert.equal(button.textContent, "nordic_update_checking");
  resolve(current);
  await pending;
  assert.deepEqual(toasts, ["Software up to date"]);
  assert.equal(button.disabled, false);
  assert.equal(button["aria-busy"], undefined);
  assert.equal(button.textContent, "nordic_check_update");
});

test("reboot stays on step four through stale staging and connection loss until the new head", async () => {
  let status = staged;
  const api = buildRuntime({ getJson: async () => {
    if (!status) throw new TypeError("device disconnected");
    return status;
  } });
  await api.reboot();
  for (const next of [staged, null, staged]) {
    status = next;
    await api.refreshGitPullStatus({ ttlMs: 0 });
    assert.equal(api.node("updateStep4")["aria-current"], "step");
    assert.equal(api.node("btnUpdateReboot").disabled, true);
    assert.equal(api.node("btnUpdateReboot")["aria-busy"], "true");
    assert.equal(api.node("btnUpdateReboot").textContent, "Waiting for restart…");
  }
  status = { ...current, head: "new", available: false, state: "fetch_error" };
  await api.refreshGitPullStatus({ ttlMs: 0 });
  assert.equal(api.node("updateStep1")["aria-current"], "step");
  assert.equal(api.node("btnUpdateReboot").disabled, false);
  assert.equal(api.node("btnUpdateReboot")["aria-busy"], undefined);
  assert.equal(api.timers.size, 0);
});

test("reboot cancellation and explicit API rejection restore step three", async () => {
  for (const approved of [false, true]) {
    let starts = 0;
    const errors = [];
    const api = buildRuntime({ getJson: async () => staged, appConfirm: async () => approved,
      runTool: async (_action, _payload, options) => {
        starts++;
        options.onStarted();
        throw new Error("reboot rejected", { cause: { ok: false } });
      },
      showError: (...args) => errors.push(args) });
    await api.reboot();
    assert.equal(starts, Number(approved));
    assert.equal(errors.length, Number(approved));
    assert.equal(api.node("updateStep3")["aria-current"], "step");
    assert.equal(api.node("btnUpdateReboot").disabled, false);
  }
});

test("same HEAD without staging settles without a Git-status disconnect, except while busy", async () => {
  let status = staged;
  const disconnect = new TypeError("device disconnected");
  const api = buildRuntime({
    getJson: async () => {
      if (!status) throw disconnect;
      return status;
    },
    runTool: async (_action, _payload, options) => { options.onStarted(); throw disconnect; },
  });
  await api.reboot();
  assert.equal(api.node("updateStep4")["aria-current"], "step");
  status = { ...current, state: "busy" };
  await api.refreshGitPullStatus({ ttlMs: 0 });
  assert.equal(api.node("updateStep4")["aria-current"], "step");
  status = current;
  await api.refreshGitPullStatus({ ttlMs: 0 });
  assert.equal(api.node("updateStep1")["aria-current"], "step");
});

test("startup connection error, plain 500 and cancellation restore ready and report the failure", async () => {
  for (const error of [
    new TypeError("Failed to fetch"),
    Object.assign(new Error("Internal Server Error"), { status: 500, errorCode: "INVALID_JSON_RESPONSE" }),
    new DOMException("tool run cancelled", "AbortError"),
  ]) {
    const errors = [];
    const api = buildRuntime({
      getJson: async () => staged,
      runTool: async () => { throw error; },
      showError: (...args) => errors.push(args),
    });
    await api.reboot();
    assert.deepEqual(errors, [["reboot", error]]);
    assert.equal(api.node("updateStep3")["aria-current"], "step");
    assert.equal(api.timers.size, 0);
  }
});

test("reboot wait expires while offline, aborting the polling or queued request", async () => {
  let signal;
  const errors = [];
  const api = buildRuntime({
    getJson: async () => staged,
    showError: (...args) => errors.push(args),
    runTool: async (_action, _payload, options) => {
      signal = options.signal;
      options.onStarted();
      throw Object.assign(new Error("job lost during restart"), { status: 404 });
    },
  });
  await api.reboot();
  assert.equal(api.node("updateStep4")["aria-current"], "step");
  const [[expire, delay]] = api.timers;
  assert.equal(delay, 120000);
  expire();
  assert.equal(signal.aborted, true);
  assert.equal(api.timers.size, 0);
  assert.equal(api.node("updateStep3")["aria-current"], "step");
  assert.match(errors[0][1].message, /Restart was not confirmed/);
});

test("refresh after reboot remains safe without an apply button", async () => {
  let status = staged;
  const api = buildRuntime({ getJson: async () => status, missingApply: true });
  await api.reboot();
  status = { ...current, head: "new", available: false, state: "no_upstream" };
  const observed = await api.refreshGitPullStatus({ ttlMs: 0 });
  assert.equal(observed, status);
  assert.equal(api.node("updateStep1")["aria-current"], "step");
});

test("manual status uses busy and reboot hints and preserves a newly displayed detailed error", async () => {
  const toasts = [];
  let status = { available: false, state: "busy" };
  const api = buildRuntime({
    getJson: async () => status,
    showToast: (message, options) => toasts.push([message, options.tone]),
    autoUpdate: value => {
      if (!value.auto_update) return false;
      toasts.push([value.auto_update.error, "error"]);
      return true;
    },
  });
  await api.checkForGitUpdate();
  assert.deepEqual(toasts.splice(0), [["Update in progress", "hint"]]);
  status = { ...current, auto_update: { status: "error", error: "Detailed device error" } };
  await api.checkForGitUpdate();
  assert.deepEqual(toasts.splice(0), [["Detailed device error", "error"]]);
  status = staged;
  await api.reboot();
  await api.checkForGitUpdate();
  assert.deepEqual(toasts, [["Restart requested · Waiting for the device", "hint"]]);
  assert.equal(api.updateView().message, api.node("deviceUpdateState").textContent);
});
