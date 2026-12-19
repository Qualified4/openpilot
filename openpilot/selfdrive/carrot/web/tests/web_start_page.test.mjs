import assert from "node:assert/strict";
import { readFileSync } from "node:fs";
import test from "node:test";
import { runInNewContext } from "node:vm";

const read = path => readFileSync(new URL(`../${path}`, import.meta.url), "utf8");
const firstPaint = [...read("index.html").matchAll(/<script>([\s\S]*?)<\/script>/g)]
  .find(([, code]) => code.includes("dataset.carrotStartPage"))[1];
const choices = ["home", "last", "carrot", "setting", "logs", "tools"];
globalThis.window = {
  location: { search: "" },
  __CARROT_BOOTSTRAP__: {
    webSettingsSpec: [{ key: "start_page", type: "enum", default: "home", choices }],
    webSettings: {},
  },
};
const { WEB_SETTINGS_GROUPS } = await import("../src/features/tools/web_settings/schema.js");
const { applyWebSettings, getWebStartPage, recordWebLastPage } =
  await import("../src/features/tools/web_settings/state.js");

test("start menu offers Home and the current tab labels in all languages", () => {
  const { options } = WEB_SETTINGS_GROUPS.flatMap(g => g.items).find(i => i.id === "start_page");
  assert.deepEqual(options.map(o => o.value), choices);
  for (const lang of ["ko", "en", "zh"]) {
    let strings;
    const register = (_, pack) => { strings = pack.strings; };
    runInNewContext(read(`js/translations/${lang}.js`), { window: { CarrotTranslations: { register } } });
    const labels = options.map(o => strings[o.labelKey]);
    assert.ok(labels.every(Boolean));
    if (lang === "ko") assert.deepEqual(labels, ["홈", "마지막 탭", "실시간 주행", "주행 설정", "주행 기록", "기기"]);
  }
});

function checkStart(setting, last, expected) {
  const settings = { start_page: setting };
  window.__CARROT_BOOTSTRAP__.webSettings = settings;
  const document = { documentElement: { dataset: {} } };
  globalThis.localStorage = { getItem: key => key === "carrot_web_last_page" ? last : null };
  runInNewContext(firstPaint, { window, document, localStorage });
  assert.equal(document.documentElement.dataset.carrotStartPage, expected);
  applyWebSettings(settings);
  assert.equal(getWebStartPage(), expected);
}

test("first paint and app startup agree on home, explicit pages and restored history", () => {
  checkStart(undefined, "logs", "home");
  checkStart("last", null, "home");
  for (const page of choices.filter(value => value !== "last")) {
    checkStart(page, "tools", page);
    checkStart("last", page, page);
  }
});

test("legacy terminal opens Device, and invalid routes never open internal pages", () => {
  for (const [old, expected] of [["terminal", "tools"], ["branch", "home"], ["constructor", "home"]]) {
    checkStart(old, "logs", expected);
    checkStart("last", old, expected);
  }
  const writes = [];
  globalThis.localStorage = { setItem: (...args) => writes.push(args) };
  recordWebLastPage("terminal");
  recordWebLastPage("branch");
  assert.deepEqual(writes, [["carrot_web_last_page", "tools"]]);
});
