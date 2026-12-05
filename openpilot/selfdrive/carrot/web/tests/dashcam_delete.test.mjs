import assert from "node:assert/strict";
import { readFileSync } from "node:fs";
import test from "node:test";
import vm from "node:vm";

const root = new URL("..", import.meta.url);
const read = (rel) => readFileSync(new URL(rel, root), "utf8");

function loadTranslations(lang) {
  const ctx = {};
  ctx.window = ctx;
  ctx.globalThis = ctx;
  ctx.CarrotTranslations = {
    register: (code, pack) => {
      ctx[code] = pack;
    },
  };
  vm.runInNewContext(read(`js/translations/${lang}.js`), ctx);
  return ctx[lang];
}

const REQUIRED_KEYS = [
  "dashcam_storage_summary",
  "dashcam_storage_used",
  "dashcam_onroad_protected",
  "dashcam_active_protected",
  "dashcam_preserved_badge",
  "dashcam_delete_route",
  "dashcam_delete_confirm_time",
  "dashcam_delete_confirm_segments",
  "dashcam_delete_confirm_size",
  "dashcam_delete_preserved_notice",
  "dashcam_delete_irreversible",
  "dashcam_delete_success",
  "dashcam_delete_blocked_onroad",
  "dashcam_delete_blocked_active",
  "dashcam_delete_blocked_unavailable",
  "dashcam_delete_failed",
  "dashcam_deleting",
];

test("KO/EN/ZH translations define all dashcam delete and storage keys", () => {
  for (const lang of ["ko", "en", "zh"]) {
    const pack = loadTranslations(lang);
    assert.ok(pack?.strings, `${lang} strings pack missing`);
    for (const key of REQUIRED_KEYS) {
      assert.equal(typeof pack.strings[key], "string", `${lang}.strings.${key} missing`);
      assert.ok(pack.strings[key].trim().length > 0, `${lang}.strings.${key} empty`);
    }
  }
});

test("dashcam UI markup, CSS, and dialog support destructive delete confirmation and protection states", () => {
  const html = read("index.html");
  const dashcam = read("src/features/logs/dashcam.js");
  const runtime = read("src/features/logs/runtime.js");
  const nordicJs = read("src/entries/nordic.js");
  const nordicCss = read("css/pages/nordic.css");
  const dialogJs = read("src/ui/components/dialog/dialog.js");
  const dialogCss = read("src/ui/components/dialog/style.css");

  assert.match(html, /id="dashcamStorage"/);
  assert.match(dashcam, /data-action="delete-route"/);
  assert.match(dashcam, /method:\s*"DELETE"/);
  assert.match(dashcam, /\/api\/dashcam\/routes\/\$\{encodeURIComponent\(route\)\}/);
  assert.match(dashcam, /confirmDanger:\s*true/);
  assert.match(dashcam, /dashcam_delete_irreversible/);
  assert.match(dashcam, /dashcam_delete_preserved_notice/);
  assert.match(dashcam, /ONROAD_BLOCKED/);
  assert.match(dashcam, /ACTIVE_ROUTE_BLOCKED/);
  assert.match(dashcam, /DRIVE_STATE_UNAVAILABLE/);
  assert.match(dashcam, /result\?\.deletedSegments \?\?/);
  assert.match(dashcam, /result\?\.freedBytes \?\?/);
  assert.match(dashcam, /new Event\("carrot:dashcamchange"\)/);
  assert.doesNotMatch(dashcam, /if \(error\?\.status === 409 \|\| error\?\.status === 404\)/);
  assert.match(runtime, /action === "delete-route"/);
  assert.match(nordicJs, /carrot:dashcamchange/);

  assert.match(dialogJs, /confirmDanger/);
  assert.match(dialogJs, /classList\.toggle\("btn--danger"/);
  assert.match(dialogCss, /#appDialogConfirm\.btn--danger/);
  assert.match(dialogCss, /\.app-dialog__deleteBrief/);

  // Nordic design rules: >= 44px touch target, 4px/8px grid, tabular-nums, semantic tokens only
  assert.match(nordicCss, /#pageLogs \.nordic-route-delete\.btn \{[^}]*min-height:\s*44px/s);
  assert.match(nordicCss, /#pageLogs \.dashcam-route-badge \{[^}]*margin-block:\s*4px;[^}]*padding:\s*4px 8px;/s);
  assert.match(nordicCss, /\.dashcam-storage__badge \{[^}]*padding:\s*4px 8px;/s);
  assert.match(nordicCss, /\.dashcam-storage__text \{[^}]*font-variant-numeric:\s*tabular-nums/s);
  assert.doesNotMatch(
    nordicCss.slice(nordicCss.indexOf("#pageLogs .nordic-route-actions")),
    /#[0-9a-fA-F]{3,8}\b/,
    "new nordic route delete / storage styles must use semantic tokens without raw HEX",
  );
});

test("confirm dialog HTML renders route time, segment count, estimated freed space, and irreversible warning", async () => {
  const ko = loadTranslations("ko");
  const prev = {
    LANG: globalThis.LANG,
    getUIText: globalThis.getUIText,
    escapeHtml: globalThis.escapeHtml,
    localStorage: globalThis.localStorage,
    window: globalThis.window,
    document: globalThis.document,
    CURRENT_PAGE: globalThis.CURRENT_PAGE,
    isCompactLandscapeMode: globalThis.isCompactLandscapeMode,
  };
  try {
    globalThis.LANG = "ko";
    globalThis.CURRENT_PAGE = "logs";
    globalThis.isCompactLandscapeMode = () => false;
    globalThis.localStorage = { getItem: () => null, setItem: () => {}, removeItem: () => {} };
    globalThis.window = new EventTarget();
    globalThis.document = { getElementById: () => null };
    globalThis.escapeHtml = (s) => String(s ?? "")
      .replace(/&/g, "&amp;")
      .replace(/</g, "&lt;")
      .replace(/>/g, "&gt;")
      .replace(/"/g, "&quot;");
    globalThis.getUIText = (key, fallback, vars) => {
      let text = ko.strings[key] || fallback || key;
      if (vars) {
        for (const [k, v] of Object.entries(vars)) text = text.replaceAll(`{${k}}`, String(v));
      }
      return text;
    };

    const mod = await import("../src/features/logs/dashcam.js");
    const html = mod.dashcamDeleteConfirmHtml({
      route: "0000042a--0123456789",
      segmentCount: 4,
      sizeBytes: 150 * 1024 * 1024,
      routeStartEpoch: 1764825600,
      routeEndEpoch: 1764825840,
      preserved: true,
    });
    assert.match(html, /0000042a--0123456789/);
    assert.match(html, /구간 4개/);
    assert.match(html, /150\.0 MiB/);
    assert.match(html, /자동 삭제 보호/);
    assert.match(html, /복구할 수 없습니다/);
  } finally {
    for (const [k, v] of Object.entries(prev)) {
      if (v === undefined) delete globalThis[k];
      else globalThis[k] = v;
    }
  }
});
