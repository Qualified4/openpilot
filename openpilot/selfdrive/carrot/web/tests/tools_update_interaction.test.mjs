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

function buildRuntime({ getJson, appConfirm = async () => true, runTool = async () => {}, showError = () => {} }) {
  const nodes = new Map();
  const document = { getElementById(id) {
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
    "bindOnce", "appConfirm", "runTool", "showError"];
  const create = new Function(...names, `
    let gitPullStatus = null, gitPullStatusRevision = 0, gitPullStatusLoadedAt = 0;
    let gitPullStatusPromise = null, manualGitCheckPromise = null, updateRestart = null;
    ${statusSource}
    ${rebootSource}
    return {checkForGitUpdate, refreshGitPullStatus, gitUpdateView};
  `);
  const result = create(document, text, getJson, (time, ttl) => Date.now() - time < ttl, () => {},
    (id, handler) => { bindings[id] = handler; }, appConfirm, runTool, showError);
  return { ...result, node: id => document.getElementById(id), reboot: bindings.btnUpdateReboot };
}

test("web action hover always requires hover and a fine pointer", () => {
  for (const folder of ["../css/", "../src/"]) {
    const root = new URL(folder, import.meta.url);
    for (const name of readdirSync(root, { recursive: true })) {
      if (!name.endsWith(".css") || /^(generated|vendor)\//.test(name)) continue;
      const css = readFileSync(new URL(name, root), "utf8")
        .replace(/\/\*[\s\S]*?\*\/|"(?:\\.|[^"\\])*"|'(?:\\.|[^'\\])*'/g, "");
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
  const window = { CarrotToolsRuntime: {
    checkForGitUpdate: () => new Promise(done => { resolve = done; }),
    updateView: { message: "Software up to date", hasError: false },
  } };
  const check = new Function("window", "document", "CURRENT_PAGE", "nordicText", "showAppToast",
    `${runSource(nordic, "async function checkNordicUpdate(", 'document.getElementById("nordicHomeRvAction")')}
    return checkNordicUpdate;`)(window, { getElementById: () => null }, "tools", key => key,
    message => toasts.push(message));
  const pending = check({ currentTarget: button });
  assert.equal(button.disabled, true);
  assert.equal(button["aria-busy"], "true");
  assert.equal(button.textContent, "nordic_update_checking");
  resolve();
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
  }
  status = { ...current, head: "new" };
  await api.refreshGitPullStatus({ ttlMs: 0 });
  assert.equal(api.node("updateStep1")["aria-current"], "step");
  assert.equal(api.node("btnUpdateReboot").disabled, false);
});

test("reboot cancellation and explicit API rejection restore step three", async () => {
  for (const approved of [false, true]) {
    let starts = 0;
    const errors = [];
    const api = buildRuntime({ getJson: async () => staged, appConfirm: async () => approved,
      runTool: async () => { starts++; throw new Error("reboot rejected", { cause: { ok: false } }); },
      showError: (...args) => errors.push(args) });
    await api.reboot();
    assert.equal(starts, Number(approved));
    assert.equal(errors.length, Number(approved));
    assert.equal(api.node("updateStep3")["aria-current"], "step");
    assert.equal(api.node("btnUpdateReboot").disabled, false);
  }
});

test("a disconnected reboot request can settle after reconnecting with no staged update", async () => {
  let status = staged;
  const disconnect = new TypeError("device disconnected");
  const api = buildRuntime({
    getJson: async () => {
      if (!status) throw disconnect;
      return status;
    },
    runTool: async () => { throw disconnect; },
  });
  await api.reboot();
  assert.equal(api.node("updateStep4")["aria-current"], "step");
  status = null;
  await api.refreshGitPullStatus({ ttlMs: 0 });
  status = { ...current, state: "busy" };
  await api.refreshGitPullStatus({ ttlMs: 0 });
  assert.equal(api.node("updateStep4")["aria-current"], "step");
  status = current;
  await api.refreshGitPullStatus({ ttlMs: 0 });
  assert.equal(api.node("updateStep1")["aria-current"], "step");
});
