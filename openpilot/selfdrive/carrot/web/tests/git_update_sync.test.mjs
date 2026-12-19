import assert from "node:assert/strict";
import { readFileSync } from "node:fs";
import test from "node:test";
import vm from "node:vm";

const source = readFileSync(new URL("../src/features/tools/runtime.js", import.meta.url), "utf8");
function section(from, to) {
  return source.slice(source.indexOf(from), source.indexOf(to, source.indexOf(from)));
}
function fixture() {
  const nodes = new Map();
  const document = {
    getElementById(id) {
      if (!nodes.has(id)) nodes.set(id, {
        classList: { toggle() {} }, dataset: {}, removeAttribute() { delete this.dataset.gitBehind; },
      });
      return nodes.get(id);
    },
  };
  const env = {
    document, AbortController, setTimeout: () => 1, clearTimeout() {}, UPDATE_RESTART_TIMEOUT_MS: 120000,
    handleWebAutoUpdateStatus() {}, hasFreshPageData: (stamp, ttl) => stamp > 0 && ttl > 0,
    getUIText: (key, _, args) => args ? key + args.count : key,
    bulkGet: async () => ({ UpdateAvailable: "1" }),
  };
  const ctx = vm.createContext(env);
  vm.runInContext(section("let gitPullStatus =", "let uiWarmupTimer") +
    section("function renderGitPullStatus(", "function startGitPullStatusPolling") +
    section("function didGitPullUpdate(", "async function confirmText"), ctx);
  function expectUi(message, label, count) {
    const node = id => document.getElementById(id);
    for (const id of ["nordicUpdateStatus", "deviceUpdateState"]) assert.equal(node(id).textContent, message);
    // Download and "reboot to apply" are separate buttons in one row, and the
    // home restart button becomes the apply action once an update is staged.
    const ready = label === "nordic_reboot_apply";
    assert.equal(node("btnGitPull").hidden, !label || ready);
    assert.equal(node("btnUpdateReboot").hidden, !ready);
    assert.equal(node("nordicHomeReboot").dataset.ready, String(ready));
    assert.equal(node("nordicHomeReboot").textContent, ready ? label : "nordic_reboot");
    if (ready) assert.equal(node("btnUpdateReboot").textContent, label);
    else if (label) assert.equal(node("gitPullLabel").textContent, label);
    assert.equal(node("btnTools").dataset.gitBehind, count);
    assert.equal(node("gitPullBadge").hidden, !count);
    if (count) assert.equal(node("gitPullBadge").textContent, count);
  }
  return { ctx, expectUi };
}

const latest = { available: true, head: "old", behind: 0, staged_update: { ready: false } };
test("home update accent follows actionable and in-progress updates and clears when settled", () => {
  const { ctx } = fixture();
  const card = ctx.document.getElementById("nordicHomeUpdate");
  for (const [status, active, restart, action] of [
    [{}, false],
    [latest, false],
    [{ ...latest, behind: 2 }, true],
    [{ ...latest, state: "busy" }, true],
    [{ ...latest, auto_update: { status: "waiting" } }, true],
    [latest, true, null, "git_pull"],
    [latest, false, null, "rebuild_all"],
    [{ ...latest, staged_update: { ready: true } }, true],
    [latest, true, { phase: "requested" }],
    [{ ...latest, diverged: true }, true],
    [{ available: false, state: "fetch_error" }, false],
    [latest, false],
  ]) {
    ctx.toolsNotificationJobs = action ? [{ action, status: "running" }] : [];
    ctx.renderGitPullStatus(status, restart);
    assert.equal(card.dataset.updateActive, String(active), action || card.dataset.updateActive);
  }
});

test("changing the device badge realigns the indicator after the count is rendered", () => {
  const { ctx } = fixture();
  const counts = [];
  ctx.realignNavIndicator = () => counts.push(ctx.document.getElementById("btnTools").dataset.gitBehind);
  for (const behind of [0, 3, 12, 12, 0]) ctx.renderGitPullStatus({ ...latest, behind });
  assert.deepEqual(counts, ["3", "12", undefined]);
});

test("poll, TTL hit, manual completion, reboot and disconnect keep both cards and badges together", async () => {
  const { ctx, expectUi } = fixture();
  ctx.getJson = async () => latest;
  await ctx.refreshGitPullStatus();
  expectUi("nordic_latest");
  const available = { ...latest, behind: 1 };
  ctx.getJson = async () => available;
  await ctx.refreshGitPullStatus({ ttlMs: 0 });
  ctx.getJson = () => assert.fail("TTL hit fetched");
  assert.equal(await ctx.refreshGitPullStatus(), available);
  expectUi("nordic_update_count1", "dev_pull", "1");
  assert.ok(ctx.showManualStagedUpdate({ ok: true, staged: true, staged_commit: "next" }));
  expectUi("nordic_update_ready", "nordic_reboot_apply");
  ctx.getJson = async () => ({ ...latest, head: "next" });
  await ctx.refreshGitPullStatus({ force: true });
  expectUi("nordic_latest");
  assert.equal(ctx.showManualStagedUpdate({ reboot_required: true, staged_commit: "next" }), false);
  ctx.getJson = async () => { throw new Error("offline"); };
  await ctx.refreshGitPullStatus({ force: true });
  expectUi("nordic_update_request_failed · offline");
});

test("marker, automatic pending and legacy readiness are qualified by their source", async () => {
  const { ctx, expectUi } = fixture();
  for (const [status, message] of [
    [{ ...latest, behind: 1, staged_update: { ready: true } }, "nordic_update_ready"],
    [{ ...latest, auto_update: { status: "reboot_pending", target_head: "next" } }, "nordic_update_ready"],
    [{ ...latest, auto_update: { status: "reboot_pending", target_head: latest.head } }, "nordic_latest"],
    [{ available: true, behind: 0, head: "old" }, "nordic_update_ready"],
    [latest, "nordic_latest"],
    [{ available: false, state: "fetch_error", staged_update: { ready: true } }, "nordic_update_ready"],
    [{ available: false, state: "fetch_error", staged_update: { ready: false } }, "nordic_update_fetch_failed"],
  ]) {
    ctx.getJson = async () => status;
    await ctx.refreshGitPullStatus({ force: true });
    expectUi(message, message === "nordic_update_ready" ? "nordic_reboot_apply" : undefined);
  }
});

test("a staged update keeps its reboot button and names why the automatic reboot failed", async () => {
  const { ctx, expectUi } = fixture();
  for (const [auto_update, reason] of [
    [{ status: "error", error_code: "reboot_monitor_failed", error: "Params unavailable" },
      " · nordic_update_reboot_failed · Params unavailable · reboot_monitor_failed"],
    [{ status: "reboot_blocked", error_code: "duplicate_reboot_blocked" },
      " · nordic_update_reboot_blocked · duplicate_reboot_blocked"],
    [{ status: "reboot_pending" }, ""],
  ]) {
    ctx.getJson = async () => ({ ...latest, behind: 1, staged_update: { ready: true }, auto_update });
    await ctx.refreshGitPullStatus({ force: true });
    expectUi(`nordic_update_ready${reason}`, "nordic_reboot_apply");
  }
});

test("each kind of failure names its own cause", async () => {
  const { ctx, expectUi } = fixture();
  const auto = fields => ({ ...latest, behind: 1, auto_update: { status: "error", ...fields } });
  for (const [status, message] of [
    [{ available: false, state: "fetch_error",
      error: "fatal: unable to access 'https://example.com/a.git/': Could not resolve host: example.com" },
    "nordic_update_fetch_failed · Could not resolve host: example.com"],
    [{ available: false, state: "no_upstream", error: "no upstream branch" }, "nordic_update_no_upstream"],
    [{ available: false, state: "error", error: "not a git repository" }, "nordic_update_git_failed · not a git repository"],
    [auto({ error: "checksum mismatch", error_code: "runtime_package_failed" }),
      "nordic_update_auto_failed · checksum mismatch · runtime_package_failed"],
    [auto({ status: "reboot_blocked", error_code: "duplicate_reboot_blocked" }),
      "nordic_update_reboot_blocked · duplicate_reboot_blocked"],
    [auto({ status: "waiting", error_code: "trial_pending" }), "nordic_update_trial_pending"],
    [{}, "nordic_update_unknown"],
  ]) {
    ctx.getJson = async () => status;
    await ctx.refreshGitPullStatus({ force: true });
    expectUi(message);
  }
  assert.ok(ctx.updateFailureReason("x".repeat(500)).length <= 60);
});

test("busy and automatic waiting show progress on both cards", async () => {
  const { ctx, expectUi } = fixture();
  for (const status of [{ available: false, state: "busy" }, { ...latest, behind: 1, auto_update: { status: "waiting" } }]) {
    ctx.getJson = async () => status;
    await ctx.refreshGitPullStatus({ force: true });
    expectUi("nordic_update_busy");
  }
});

test("a slow poll cannot replace manual completion or a newer forced response", async () => {
  const { ctx, expectUi } = fixture();
  ctx.getJson = async () => ({ ...latest, behind: 1 });
  await ctx.refreshGitPullStatus();
  let finish;
  ctx.getJson = () => new Promise(resolve => { finish = resolve; });
  const poll = ctx.refreshGitPullStatus({ ttlMs: 0 });
  ctx.showManualStagedUpdate({ reboot_required: true, staged_commit: "next" });
  finish(latest);
  await poll;
  expectUi("nordic_update_ready", "nordic_reboot_apply");
  const slow = ctx.refreshGitPullStatus({ force: true });
  ctx.getJson = async () => latest;
  await ctx.refreshGitPullStatus({ force: true });
  finish({ ...latest, behind: 1 });
  await slow;
  expectUi("nordic_latest");
});

function restartFixture() {
  const { ctx } = fixture();
  const handlers = new Map();
  const actions = [];
  const urls = [];
  let confirmations = 0;
  ctx.bindOnce = (id, handler) => handlers.set(id, handler);
  ctx.getJson = async url => {
    urls.push(url);
    return { ...latest, staged_update: { ready: true, target_commit: "target-a" } };
  };
  ctx.appConfirm = async () => { confirmations += 1; return true; };
  ctx.runTool = async action => actions.push(action);
  ctx.showAppToast = () => {};
  ctx.showError = (_action, error) => { throw error; };
  vm.runInContext(section('  bindOnce("btnUpdateReboot"', '  bindOnce("btnGitSync"') +
    section('  bindOnce("btnReboot"', '  const sysCmdForm'), ctx);
  return { ctx, handlers, actions, urls, get confirmations() { return confirmations; } };
}

test("Step 4 uses local reads before and after confirmation, independent of a forced refresh", async () => {
  const f = restartFixture();
  const readLocal = f.ctx.getJson;
  let release;
  f.ctx.getJson = url => url.endsWith("?force=1")
    ? new Promise(resolve => { release = resolve; })
    : readLocal(url);
  const remote = f.ctx.refreshGitPullStatus({ force: true });
  await f.handlers.get("btnUpdateReboot")();
  release(latest);
  await remote;
  assert.deepEqual(f.urls, ["/api/tools/git_status", "/api/tools/git_status"]);
  assert.deepEqual(f.actions, ["reboot"]);
  assert.equal(f.confirmations, 1);
});

test("Step 4 refuses reboot when the staged target changes after confirmation", async () => {
  const f = restartFixture();
  const firstRead = f.ctx.getJson;
  f.ctx.getJson = async url => {
    const state = await firstRead(url);
    if (f.urls.length === 2) state.staged_update.target_commit = "target-b";
    return state;
  };
  await f.handlers.get("btnUpdateReboot")();
  assert.deepEqual(f.urls, ["/api/tools/git_status", "/api/tools/git_status"]);
  assert.deepEqual(f.actions, []);
});

test("ordinary reboot sends a staged update to the apply control without a confirmation or command", async () => {
  const f = restartFixture();
  const applyButton = f.ctx.document.getElementById("btnUpdateReboot");
  const scrolls = [];
  applyButton.focus = () => assert.fail("The apply control should not receive programmatic focus");
  applyButton.scrollIntoView = options => scrolls.push(options.block);
  await f.handlers.get("btnReboot")();
  assert.deepEqual(scrolls, ["nearest"]);
  assert.equal(f.confirmations, 0);
  assert.deepEqual(f.actions, []);
  assert.deepEqual(f.urls, ["/api/tools/git_status"]);
});

test("force sync appears only while the installed commit is outside the remote history", async () => {
  const { ctx } = fixture();
  const diverged = { ...latest, state: "ok", behind: 2, ahead: 1, diverged: true };
  const failed = { status: "error", error_code: "runtime_package_failed", error: "git failed" };
  for (const [status, shown] of [
    [latest, false],
    [{ ...latest, behind: 2 }, false],
    [{ ...latest, behind: 2, diverged: false, auto_update: failed }, false],
    [diverged, true],
    [{ ...diverged, behind: 0 }, true],
    [{ ...diverged, auto_update: failed }, true],
    [{ ...diverged, staged_update: { ready: true } }, false],
    [{ ...diverged, state: "busy", available: false }, false],
    [{ ...diverged, state: "fetch_error", available: false }, false],
  ]) {
    ctx.getJson = async () => status;
    await ctx.refreshGitPullStatus({ force: true });
    const node = id => ctx.document.getElementById(id);
    assert.equal(node("btnGitForceSync").hidden, !shown, JSON.stringify(status));
    assert.equal(node("deviceUpdateState").textContent === "nordic_update_diverged", shown);
  }
});

test("force sync runs once after one confirmation and not at all without it", async () => {
  for (const approved of [true, false]) {
    const f = restartFixture();
    const prompts = [];
    f.ctx.appConfirm = async message => { prompts.push(message); return approved; };
    await f.handlers.get("btnGitForceSync")();
    assert.deepEqual(prompts, ["git_force_sync_confirm"]);
    assert.deepEqual(f.actions, approved ? ["git_force_sync"] : []);
  }
  for (const language of ["ko", "en", "zh"]) {
    const strings = readFileSync(new URL(`../js/translations/${language}.js`, import.meta.url), "utf8");
    for (const key of ["git_force_sync_title", "git_force_sync_confirm", "nordic_update_diverged"]) {
      assert.match(strings, new RegExp(`\\b${key}: "[^"]+"`), `${language}.${key}`);
    }
  }
});

test("ordinary reboot is allowed when only a past automatic update was rejected", async () => {
  const f = restartFixture();
  Object.assign(f.ctx, { UI_STRINGS: { en: {} }, LANG: "en" });
  const rejected = { status: "error", error_code: "update_rejected", error: "x: rejected", target_head: "bad" };
  f.ctx.getJson = async url => {
    f.urls.push(url);
    return { ...latest, behind: 1, target_head: "next", auto_update: rejected };
  };
  await f.handlers.get("btnReboot")();
  assert.equal(f.confirmations, 1);
  assert.deepEqual(f.actions, ["reboot"]);
});

test("ordinary reboot stays blocked while an update job runs or the checkout cannot be read", async () => {
  const rejected = { status: "error", error_code: "update_rejected", target_head: "bad" };
  for (const state of [
    { ...latest, state: "busy", auto_update: { status: "waiting", error_code: "trial_pending" } },
    { ...latest, state: "error", auto_update: rejected },
    { ...latest, available: false, auto_update: rejected },
  ]) {
    const f = restartFixture();
    f.ctx.getJson = async url => { f.urls.push(url); return state; };
    await f.handlers.get("btnReboot")();
    assert.equal(f.confirmations, 0);
    assert.deepEqual(f.actions, []);
  }
});
