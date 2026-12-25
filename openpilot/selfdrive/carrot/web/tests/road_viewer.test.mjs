import assert from "node:assert/strict";
import test from "node:test";
import { readFileSync } from "node:fs";
import { runInNewContext } from "node:vm";
import { ensureRoadViewerConnection, openRoadViewerSettings, roadViewerError, chooseRoadViewerVideos, formatTransferBytes } from "../src/features/road_viewer/index.js";
import { roadViewerRouteProgress } from "../src/features/logs/dashcam.js";

function setup(t) {
  const previous = new Map();
  const set = (name, value) => {
    if (!previous.has(name)) previous.set(name, globalThis[name]);
    globalThis[name] = value;
  };
  t.after(() => { for (const [name, value] of previous) { if (value === undefined) delete globalThis[name]; else globalThis[name] = value; } });
  set("getUIText", (_key, fallback) => fallback);
  set("showAppToast", () => {});
  return set;
}

test("drive progress shows at most 20 ordered segments and a status marker for the rest", (t) => {
  const set = setup(t);
  set("getUIText", (_key, fallback, values) => fallback.replace(/\{(\w+)\}/g, (_, key) => values[key]));
  set("escapeHtml", String);
  for (const [total, markerStatus] of [[5, null], [20, null], [23, "uploaded"], [24, "unuploaded"], [84, "partial"]]) {
    const segmentStatus = (i) => i < 20 || markerStatus === "uploaded" ? "uploaded"
      : i === 22 && markerStatus === "partial" ? "partial" : "unuploaded";
    const segments = Object.fromEntries(Array.from({ length: total }, (_, i) => [`drive--${i}`, segmentStatus(i)]));
    const uploaded = Object.values(segments).filter((status) => status === "uploaded").length;
    const html = roadViewerRouteProgress({
      route: "drive",
      road_viewer: { paired: true, total_segments: total, uploaded_segments: uploaded, segments },
    });
    assert.equal([...html.matchAll(/<i class="sent"><\/i>/g)].length, Math.min(total, 20));
    assert.match(html, new RegExp(`aria-label="Sent · ${uploaded}/${total}"`));
    const marker = /class="nordic-segment-more" data-status="([^"]+)" title="\+(\d+)">\+<\/span>/.exec(html);
    assert.deepEqual(marker?.slice(1) ?? null, markerStatus ? [markerStatus, String(total - 20)] : null);
  }
});

test("drive progress draws the overflow glyph with two 2.5px bars in a 16px badge", () => {
  const css = readFileSync(new URL("../css/pages/nordic.css", import.meta.url), "utf8");
  assert.match(css, /\.nordic-segment-bar \{[^}]*height: 16px;/);
  assert.match(css, /\.nordic-segment-more \{[^}]*width: 16px;[^}]*height: 16px;[^}]*font-size: 0;[^}]*line-height: 0;/);
  assert.match(css, /\.nordic-segment-more::before \{ width: 10px; height: 2\.5px; \}/);
  assert.match(css, /\.nordic-segment-more::after \{ width: 2\.5px; height: 10px; \}/);
  assert.match(css, /\.nordic-route-actions > \.btn \{ padding-inline: 12px;/);
});

test("connected Road Viewer needs no destination dialog", async (t) => {
  const set = setup(t);
  set("openAppDialog", () => assert.fail("Connected uploads must not open a destination dialog"));
  set("getJson", async (url) => {
    assert.equal(url, "/api/road-viewer/status");
    return { state: "connected" };
  });
  assert.equal(await ensureRoadViewerConnection(), true);
});

test("cancelled pairing and status errors stop Road Viewer uploads", async (t) => {
  const set = setup(t);
  set("getJson", async () => ({ state: "disconnected" }));
  set("openAppDialog", async () => null);
  assert.equal(await ensureRoadViewerConnection(), false);
  set("getJson", async () => { throw new Error("unreachable"); });
  assert.equal(await ensureRoadViewerConnection(), false);
});

test("direct upload selects only its supported file scope and contacts only its destination", async () => {
  const source = readFileSync(new URL("../src/features/logs/dashcam.js", import.meta.url), "utf8");
  const fn = source.slice(source.indexOf("async function uploadDashcamSegments("), source.indexOf("async function uploadRecentDashcamSegments("));
  for (const destination of [undefined, "road_viewer"]) {
    const calls = [];
    const context = {
      dashcamUploadActiveJobId: null,
      getRememberedDashcamUploadJob: () => null,
      ensureRoadViewerConnection: async () => { calls.push("connection"); return true; },
      chooseRoadViewerVideos: async () => { calls.push('video-options'); return null; },
      postJson: async (url, body) => { if (destination) assert.equal(body.include_front, true); calls.push(url); return { summaries: [{}] }; },
      dashcamUploadStats: () => ({}),
      dashcamUploadConfirmHtml: () => "summary",
      getUIText: (_key, fallback) => fallback,
      appConfirm: async () => { calls.push("confirmation"); return false; },
      openAppDialog: async (dialog) => {
        assert.equal(destination, undefined);
        assert.equal(dialog.choices.map((choice) => choice.value).join(","), "default,all");
        calls.push("file-scope");
        return "default";
      },
      showAppToast: () => assert.fail("Unexpected upload error"),
    };
    const upload = runInNewContext(`${fn}; uploadDashcamSegments`, context);
    await upload(["route--0"], destination ? { destination } : {});
    assert.deepEqual(calls, destination
      ? ["connection", "video-options"]
      : ["file-scope", "/api/dashcam/upload/summary", "confirmation"]);
  }
});

test("pairing uses only the Carrot backend and credentials never enter browser storage", async (t) => {
  const set = setup(t);
  const calls = [];
  set("localStorage", { setItem() { assert.fail("Connection data must not be saved in the browser"); } });
  set("getJson", async () => ({ state: "disconnected", url: "", error: "" }));
  set("openAppDialog", async () => "pair");
  set("postJson", async (...args) => { calls.push(args); return { ok: true, state: "connected" }; });
  let count = 0;
  set("appForm", async (_message, options) => {
    const value = count++ === 0 ? "https://example.test:18443/" : "PAIR-CODE";
    if (count === 2) assert.equal(options.inputType, "password");
    await options.onSubmit(value);
    return value;
  });
  assert.equal(await openRoadViewerSettings(), true);
  assert.deepEqual(calls, [["/api/road-viewer/pair", { url: "https://example.test:18443/", code: "PAIR-CODE" }]]);
});

test("offline disconnect still uses the local backend", async (t) => {
  const set = setup(t);
  set("getJson", async () => ({ state: "unreachable", url: "https://example.test:18443", error: "unreachable" }));
  set("openAppDialog", async () => "disconnect");
  set("appConfirm", async () => true);
  set("postJson", async (url, data) => { assert.equal(url, "/api/road-viewer/disconnect"); assert.deepEqual(data, {}); });
  assert.equal(await openRoadViewerSettings(), false);
});

test("untrusted error bodies do not appear in the UI", (t) => {
  setup(t);
  assert.equal(roadViewerError({ payload: { error: "secret from a remote proxy" } }),
    "Road Viewer request failed. Check the connection and retry.");
});


test("recent and individual log menus expose both destinations at the same level", async () => {
  const runtime = readFileSync(new URL("../src/features/logs/runtime.js", import.meta.url), "utf8");
  const calls = [];
  const context = {
    getUIText: (_key, fallback) => fallback,
    dashcamState: { selected: new Set() },
    LOGS_MENU_SORT: "sort", LOGS_MENU_UPLOAD: "upload_recent", LOGS_RECENT_UPLOAD_LIMITS: [2, 5, 10],
    uploadRecentDashcamSegments: async (...args) => calls.push(args),
  };
  const code = runtime.slice(runtime.indexOf("function logsMenuChoices()"), runtime.indexOf("async function openLogsMenu()"));
  const menu = runInNewContext(`${code}; ({ choices: logsMenuChoices(), run: runLogsMenuAction })`, context);
  for (const count of [2, 5, 10]) {
    for (const prefix of ["upload_recent", "upload_recent_road_viewer"]) {
      const action = `${prefix}:${count}`;
      assert.ok(menu.choices.some((choice) => choice.value === action));
      await menu.run(action);
    }
  }
  assert.deepEqual(calls, [[2], [2, "road_viewer"], [5], [5, "road_viewer"], [10], [10, "road_viewer"]]);
  const source = readFileSync(new URL("../src/features/logs/dashcam.js", import.meta.url), "utf8");
  const start = source.indexOf("async function showDashcamSegmentMenu(");
  const fn = source.slice(start, source.indexOf("\n}\n", start) + 3);
  for (const action of ["upload", "upload_road_viewer"]) {
    const uploads = [];
    const show = runInNewContext(`${fn}; showDashcamSegmentMenu`, {
      getUIText: context.getUIText, dashcamState: { routes: [] },
      formatDashcamSegmentTimeLabel: () => "", formatDashcamSegmentFullTime: () => "",
      openAppDialog: async ({ choices }) => {
        assert.ok(choices.some((choice) => choice.value === "upload"));
        assert.ok(choices.some((choice) => choice.value === "upload_road_viewer"));
        return action;
      },
      uploadDashcamSegments: async (segments, options) => uploads.push({ segments: Array.from(segments), destination: options?.destination || "web" }),
      startRoadViewerTransfer: async (segments) => uploads.push({ segments: Array.from(segments), destination: "road_viewer" }),
    });
    await show("route", "route--1");
    assert.deepEqual(uploads, [{ segments: ["route--1"], destination: action === "upload" ? "web" : "road_viewer" }]);
  }
});


test("log menu sends the selection across routes, including collapsed routes", async () => {
  const runtime = readFileSync(new URL("../src/features/logs/runtime.js", import.meta.url), "utf8");
  const code = runtime.slice(runtime.indexOf("function logsMenuChoices()"), runtime.indexOf("async function openLogsMenu()"));
  const selected = new Set(["00000395--0d0eda17c5--1", "00000396--0d0eda17c6--4"]);
  const calls = [];
  const menu = runInNewContext(`${code}; ({ choices: logsMenuChoices, run: runLogsMenuAction })`, {
    dashcamState: { selected, routes: [], expanded: new Set() },
    getUIText: (_key, fallback, values) => fallback.replace("{count}", values?.count),
    LOGS_MENU_SORT: "sort", LOGS_MENU_UPLOAD: "upload_recent", LOGS_RECENT_UPLOAD_LIMITS: [2, 5, 10],
    startRoadViewerTransfer: (segments, options) => calls.push({ segments: Array.from(segments), onlyUnuploaded: options.onlyUnuploaded }),
  });
  assert.equal(menu.choices().find((item) => item.value === "upload_selected_road_viewer").label,
    "Send 2 selected segments to Road Viewer");
  await menu.run("upload_selected_road_viewer");
  assert.deepEqual(calls, [{ segments: Array.from(selected), onlyUnuploaded: false }]);
  selected.clear();
  assert.ok(!menu.choices().some((item) => item.value === "upload_selected_road_viewer"));
});


test("Road Viewer goes on to pairing for a selection larger than the old 50-segment cap", async () => {
  const source = readFileSync(new URL("../src/features/logs/dashcam.js", import.meta.url), "utf8");
  const fn = source.slice(source.indexOf("async function uploadDashcamSegments("), source.indexOf("async function uploadRecentDashcamSegments("));
  const messages = [];
  let paired = 0;
  const upload = runInNewContext(`${fn}; uploadDashcamSegments`, {
    dashcamUploadActiveJobId: null, getRememberedDashcamUploadJob: () => null,
    roadViewerError: (code) => code, showAppToast: (message) => messages.push(message),
    ensureRoadViewerConnection: async () => { paired += 1; return false; },
  });
  await upload(Array.from({ length: 51 }, (_, i) => `route--${i}`), { destination: "road_viewer" });
  assert.equal(paired, 1);
  assert.deepEqual(messages, []);
});

test('video choices default off, can be selected independently, and cancel sends nothing', async (t) => {
  const set = setup(t);
  set('escapeHtml', value => value);
  for (const mode of ['default', 'front', 'wide', 'cancel']) {
    const inputs = new Map();
    set('document', { getElementById: id => {
      const input = { checked: false, addEventListener: (_name, fn) => { input.change = fn; } };
      inputs.set(id, input); return input;
    } });
    set('openAppDialog', options => {
      assert.equal((options.messageHtml.match(/type="checkbox"/g) || []).length, 2);
      assert(!options.messageHtml.includes(' checked'));
      return Promise.resolve().then(() => {
        if (['front', 'wide'].includes(mode)) {
          const input = inputs.get('rv-include_' + mode); input.checked = true; input.change();
        }
        return mode !== 'cancel';
      });
    });
    assert.deepEqual(await chooseRoadViewerVideos(), mode === 'cancel' ? null : {
      include_front: mode === 'front', include_wide: mode === 'wide',
    });
  }
});

test("upload result offers copy only for web uploads", async () => {
  const source = readFileSync(new URL("../src/features/logs/dashcam.js", import.meta.url), "utf8");
  const fn = source.slice(source.indexOf("async function showDashcamUploadResult("), source.indexOf("function makeDashcamUploadCanceledError("));
  let dialog;
  const show = runInNewContext(`${fn}; showDashcamUploadResult`, {
    openAppDialog: (options) => { dialog = options; },
    getUIText: (_key, fallback) => fallback,
    dashcamUploadResultHtml: () => "",
  });
  for (const [result, expected] of [
    [{ target: "road_viewer", message: "Upload complete" }, ""],
    [{ target: "road_viewer", message: "Upload failed", retry_job_id: "retry-1" }, ""],
    [{ target: "road_viewer", message: "Upload canceled" }, ""],
    [{ target: "web", shareText: " share link ", message: "Upload complete" }, "share link"],
    [{ target: "web", message: "Upload complete" }, "Upload complete"],
  ]) {
    await show(result);
    assert.equal(dialog.copyText, expected);
    assert.equal(dialog.choices.length, result.retry_job_id ? 1 : 0);
  }
});

test('partial segment completion keeps successful rows and identifies only unfinished registration', () => {
  const source = readFileSync(new URL('../src/features/logs/dashcam.js', import.meta.url), 'utf8');
  const fn = source.slice(source.indexOf('function dashcamUploadResultHtml('), source.indexOf('async function showDashcamUploadResult('));
  const render = runInNewContext(`${fn}; dashcamUploadResultHtml`, {
    DASHCAM_UPLOAD_RESULT_VISIBLE_LIMIT: 10,
    dashcamUploadStats: () => ({ qcamera: 2, rlog: 2 }),
    dashcamUploadSummaryLabel: () => 'summary',
    escapeHtml: String,
    roadViewerError: () => 'network error',
    getUIText: (_key, fallback, values = {}) => fallback.replace(/\{(\w+)\}/g, (_, key) => values[key]),
  });
  const html = render({ target: 'road_viewer', uploaded: 1, total: 2, error: 'unreachable', results: [
    { segment: 'first--0', ok: true, transferred: true },
    { segment: 'second--1', ok: false, transferred: true },
  ] });
  assert.ok(html.includes('Upload complete 1/2'));
  assert.ok(html.includes('data-tone="success">Complete'));
  assert.ok(html.includes('Waiting for this segment to be verified and registered'));
  assert.ok(html.includes('Retry resumes unfinished segments'));
});

test('unsent upload preview coalesces changes and confirms only the current scope', async (t) => {
  const set = setup(t);
  set('escapeHtml', String);
  const status = { isConnected: true, textContent: '' };
  const confirm = { disabled: false };
  const inputs = Object.fromEntries(['front', 'wide', 'all', 'new'].map((side) => [side, {
    checked: false,
    addEventListener(_name, change) { this.change = change; },
  }]));
  set('document', { getElementById: (id) => ({
    'rv-all': inputs.all, 'rv-new': inputs.new,
    'rv-upload-summary': status,
    appDialogConfirm: confirm,
    'rv-include_front': inputs.front,
    'rv-include_wide': inputs.wide,
  }[id]) });
  let accept;
  const dialog = new Promise(resolve => { accept = resolve; });
  set('openAppDialog', () => dialog);
  const pending = [];
  set('postJson', (path, body) => {
    assert.equal(path, '/api/road-viewer/summary');

    return new Promise(resolve => pending.push({ body, resolve }));
  });

  const choice = chooseRoadViewerVideos(['route--0']);
  await Promise.resolve();
  assert.equal(confirm.disabled, true);
  assert.equal(pending[0].body.include_front, false);
  assert.equal(pending[0].body.include_wide, false);
  inputs.front.checked = true;
  inputs.front.change();
  inputs.wide.checked = true;
  inputs.wide.change();
  pending[0].resolve({ already_all_uploaded: true, queued_segments: 0 });

  await new Promise(setImmediate);
  assert.equal(status.textContent, 'Loading...');
  assert.equal(confirm.disabled, true);
  assert.equal(pending.length, 2);
  assert.equal(pending[1].body.include_front, true);
  assert.equal(pending[1].body.include_wide, true);
  const summary = { already_all_uploaded: false, queued_segments: 1, skipped_segments: 0 };
  pending[1].resolve(summary);
  await new Promise(setImmediate);
  assert.equal(confirm.disabled, false);
  inputs.all.change();
  await new Promise(setImmediate);
  assert.equal(pending[2].body.only_unuploaded, false);
  assert.equal(confirm.disabled, true);
  pending[2].resolve(summary);
  await new Promise(setImmediate);
  assert.equal(confirm.disabled, false);
  accept(true);
  assert.deepEqual(await choice, { include_front: true, include_wide: true, only_unuploaded: false, summary });
});

for (const onlyUnuploaded of [true, false]) {
  test(`direct transfer keeps the entry scope fixed (only_unuploaded=${onlyUnuploaded})`, async (t) => {
    const set = setup(t);
    set("escapeHtml", String);
    const elements = {
      "rv-upload-summary": { isConnected: true },
      appDialogConfirm: {},
      "rv-picker-connection": {},
      "rv-picker-settings": {},
      "rv-picker-retry": {},
    };
    set("document", { getElementById: (id) => elements[id] });
    let accept;
    set("openAppDialog", ({ messageHtml }) => {
      assert.match(messageHtml, /Choose videos to send/);
      assert.match(messageHtml, /checked disabled/);
      assert.doesNotMatch(messageHtml, /name="rv-mode"/);
      return new Promise((resolve) => { accept = resolve; });
    });
    let status = { state: "authentication_failed", error: "invalid_signature" };
    set("getJson", async () => status);
    const calls = [];
    const summary = { queued_files: 2, queued_segments: 1, summaries: [{ totalSize: 2048 }] };
    set("postJson", async (path, body) => {
      calls.push({ path, body });
      return summary;
    });
    const ready = "route--4";
    const chosen = chooseRoadViewerVideos(async () => [ready, ready], {
      initialOnlyUnuploaded: onlyUnuploaded, fixedScope: "Drive",
    });
    await new Promise(setImmediate);
    assert.equal(elements.appDialogConfirm.disabled, true);
    assert.equal(elements["rv-picker-settings"].hidden, false);
    assert.deepEqual(calls, []);

    status = onlyUnuploaded ? { state: "connected" }
      : { state: "authentication_failed", error: "stale_timestamp" };
    elements["rv-picker-retry"].onclick();
    await new Promise(setImmediate);
    assert.equal(elements.appDialogConfirm.disabled, false);
    assert.equal(elements["rv-picker-settings"].hidden, true);
    assert.match(elements["rv-upload-summary"].textContent, /2\.0 KiB/);
    assert.deepEqual(calls, [{
      path: "/api/road-viewer/summary",
      body: { segments: [ready], only_unuploaded: onlyUnuploaded, include_front: false, include_wide: false },
    }]);
    accept(true);
    assert.deepEqual(await chosen, {
      segments: [ready], only_unuploaded: onlyUnuploaded, include_front: false, include_wide: false, summary,
    });
  });
}

test("a sent drive opens the picker and selecting fcamera queues the missing original", async (t) => {
  const set = setup(t);
  set("escapeHtml", String);
  const controls = new Map();
  set("document", { getElementById(id) {
    if (!controls.has(id)) controls.set(id, { isConnected: true, addEventListener(_, fn) { this.change = fn; } });
    return controls.get(id);
  } });
  let accept;
  set("openAppDialog", () => new Promise(resolve => { accept = resolve; }));
  const previews = [];
  set("postJson", async (_, options) => {
    previews.push({...options});
    const queued = !options.only_unuploaded ? 3 : options.include_front ? 2 : 0;
    return { queued_files: queued, queued_segments: Number(queued > 0), already_all_uploaded: !queued };
  });
  const choice = chooseRoadViewerVideos(["route--0"]);
  await new Promise(setImmediate);
  const confirm = controls.get("appDialogConfirm");
  assert.equal(confirm.disabled, true);
  const front = controls.get("rv-include_front");
  front.checked = true;
  front.change();
  await new Promise(setImmediate);
  assert.equal(previews.at(-1).only_unuploaded, true);
  assert.equal(previews.at(-1).include_front, true);
  assert.equal(confirm.disabled, false);
  controls.get("rv-all").change();
  await new Promise(setImmediate);
  assert.equal(confirm.disabled, false);
  accept(true);
  assert.equal((await choice).only_unuploaded, false);
});

for (const onlyUnuploaded of [true, false]) {
  test(`confirmed picker starts an upload with onlyUnuploaded=${onlyUnuploaded}`, async (t) => {
    const set = setup(t);
    set("escapeHtml", String);
    const controls = new Map();
    set("document", { getElementById(id) {
      if (!controls.has(id)) controls.set(id, { isConnected: true, addEventListener(_, fn) { this.change = fn; } });
      return controls.get(id);
    } });
    let accept;
    set("openAppDialog", ({ messageHtml }) => {
      assert.ok(messageHtml.includes(`id="${onlyUnuploaded ? "rv-new" : "rv-all"}" checked`));
      return new Promise(resolve => { accept = resolve; });
    });
    const ready = "route--0";
    const previews = [];
    set("postJson", async (url, options) => {
      assert.equal(url, "/api/road-viewer/summary");
      previews.push(options);
      return { queued_files: 2, summaries: [{segment: ready}], skipped: [{segment: "recording--1"}] };
    });
    const starts = [];
    const source = readFileSync(new URL("../src/features/logs/dashcam.js", import.meta.url), "utf8");
    const fn = source.slice(source.indexOf("async function uploadDashcamSegments("), source.indexOf("async function uploadRecentDashcamSegments("));
    const upload = runInNewContext(`${fn}; uploadDashcamSegments`, {
      dashcamUploadActiveJobId: null, getRememberedDashcamUploadJob: () => null,
      ensureRoadViewerConnection: async () => true, chooseRoadViewerVideos, dashcamUploadStats: () => ({}),
      postJson: async (url, body) => {
        starts.push({ url, ...body, segments: Array.from(body.segments) });
        return { job_id: "job", queued_segments: 1, segments: [ready] };
      },
      showRoadViewerSelectionResult() {}, dashcamState: { selected: new Set(), routes: [] },
      pollDashcamUploadJob: async (_job, _progress, total) => {
        assert.equal(total, 1);
        return { ok: true, results: [] };
      },
      rememberDashcamUploadJob() {}, clearRememberedDashcamUploadJob() {},
      isLogsPageActive: () => false, getUIText: globalThis.getUIText,
    });
    const done = upload([ready, "recording--1"], {
      destination: "road_viewer", onlyUnuploaded, showProgress: false, showResult: false, showSuccessToast: false,
    });
    await new Promise(setImmediate);
    assert.equal(previews[0].only_unuploaded, onlyUnuploaded);
    const original = controls.get(onlyUnuploaded ? "rv-include_front" : "rv-include_wide");
    original.checked = true;
    original.change();
    await new Promise(setImmediate);
    assert.equal(controls.get("appDialogConfirm").disabled, false);
    accept(true);
    await done;
    assert.deepEqual(starts, [{
      url: "/api/road-viewer/start", segments: [ready], include_front: onlyUnuploaded,
      include_wide: !onlyUnuploaded, only_unuploaded: onlyUnuploaded,
    }]);
  });
}

test("transfer byte units use common binary boundaries", () => {
  for (const [value, label] of [[0, "0 B"], [1023, "1023 B"], [1024, "1.0 KiB"],
    [1048576, "1.0 MiB"], [1073741824, "1.0 GiB"], [undefined, "—"], [null, "—"], [-1, "—"]]) {
    assert.equal(formatTransferBytes(value), label);
  }
});
