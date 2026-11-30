import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createServer } from "node:http";
import test from "node:test";

const runtimeSource = await readFile(new URL("../src/features/tools/runtime.js", import.meta.url), "utf8");
const apiSource = await readFile(new URL("../js/shared/api.js", import.meta.url), "utf8");

function slice(source, from, to) {
  const start = source.indexOf(from);
  const end = source.indexOf(to, start);
  assert.ok(start >= 0 && end > start, `${from} .. ${to}`);
  return source.slice(start, end);
}

// The real poll loop and the real fetch wrappers, against a device whose
// connection drops (phone asleep, hotspot lost) while the job keeps running.
function loadRunTool(meta) {
  const body = [
    slice(apiSource, "function buildApiError(", "async function postJson("),
    slice(apiSource, "async function getJson(", "\n}\n") + "\n}\n",
    slice(apiSource, "async function postJson(", "async function getJson("),
    slice(apiSource, "function waitMs(", "\n}\n") + "\n}\n",
    slice(runtimeSource, "const TOOL_JOB_RECONNECT_LIMIT_MS", "function didGitPullUpdate("),
  ].join("\n");
  const stubs = {
    getActionLabel: () => ({ running: "Updating", done: "Updated", failed: "Update failed" }),
    getToolCommandPreview: () => "git pull",
    toolsMetaSet: (text) => meta.push(text),
    toolsProgressSet() {},
    upsertToolNotificationJob() {},
    renderToolsOut() {},
    pulseToolsLogPanel() {},
    updateToolsRunningState() {},
    refreshToolsNotificationJobs: async () => {},
    getUIText: (_key, fallback) => fallback,
    friendlyError: () => null,
    window: { setTimeout() {}, CarrotToolsNotifications: null },
  };
  const names = Object.keys(stubs);
  const factory = new Function(...names, "fetch", `let activeToolRunToken = 0;\n${body.replaceAll("TOOL_JOB_RECONNECT_PAUSE_MS = 2000", "TOOL_JOB_RECONNECT_PAUSE_MS = 50")}\nreturn runToolNow;`);
  return (base) => factory(...names.map((n) => stubs[n]), (url, options) => fetch(new URL(url, base), options));
}

async function device(dropPolls) {
  let polls = 0;
  const server = createServer((request, response) => {
    if (request.url.startsWith("/api/tools/start")) {
      response.end(JSON.stringify({ ok: true, job_id: "j1" }));
      return;
    }
    polls += 1;
    if (polls <= dropPolls) {
      request.socket.destroy();
      return;
    }
    const done = polls > dropPolls + 1;
    response.end(JSON.stringify({ ok: true, id: "j1", done, status: done ? "done" : "running", result: done ? { ok: true, staged: true } : undefined }));
  });
  await new Promise((resolve) => server.listen(0, "127.0.0.1", resolve));
  return { server, base: `http://127.0.0.1:${server.address().port}`, polls: () => polls };
}

test("a dropped job poll reattaches by job id instead of failing the update", async () => {
  const meta = [];
  const { server, base, polls } = await device(5);
  try {
    const result = await loadRunTool(meta)(base)("git_pull", {});
    assert.equal(result.ok, true);
    assert.ok(polls() >= 7);
    assert.ok(meta.some((text) => text.includes("reconnecting")), meta.join(" | "));
    assert.equal(meta.at(-1), "Updated");
    assert.ok(!meta.includes("Update failed"));
  } finally {
    server.close();
  }
});

test("a job the device no longer knows still fails at once", async () => {
  const server = createServer((request, response) => {
    if (request.url.startsWith("/api/tools/start")) return response.end(JSON.stringify({ ok: true, job_id: "j1" }));
    response.statusCode = 404;
    response.end(JSON.stringify({ ok: false, error: "unknown job" }));
  });
  await new Promise((resolve) => server.listen(0, "127.0.0.1", resolve));
  try {
    await assert.rejects(loadRunTool([])(`http://127.0.0.1:${server.address().port}`)("git_pull", {}), /unknown job/);
  } finally {
    server.close();
  }
});
