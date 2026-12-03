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
    document, handleWebAutoUpdateStatus() {}, hasFreshPageData: (stamp, ttl) => stamp > 0 && ttl > 0,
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
  expectUi("nordic_update_unknown");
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
    [{ available: false, state: "fetch_error", staged_update: { ready: false } }, "nordic_update_unknown"],
  ]) {
    ctx.getJson = async () => status;
    await ctx.refreshGitPullStatus({ force: true });
    expectUi(message, message === "nordic_update_ready" ? "nordic_reboot_apply" : undefined);
  }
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
