import assert from "node:assert/strict";
import { readFileSync } from "node:fs";
import test from "node:test";
import vm from "node:vm";

const read = (path) => readFileSync(new URL(`../${path}`, import.meta.url), "utf8");

function packs() {
  const window = {};
  const context = vm.createContext({ window, globalThis: window, console });
  for (const name of ["registry", "ko", "en", "zh"]) vm.runInContext(read(`js/translations/${name}.js`), context);
  return window.CarrotTranslations.packs;
}

test("an accepted log upload is not worded as sent in any language", () => {
  const all = packs();
  assert.equal(all.ko.actionLabels.server_tmux_log.done, "전송 요청됨");
  assert.equal(all.en.actionLabels.server_tmux_log.done, "Upload requested");
  assert.equal(all.zh.actionLabels.server_tmux_log.done, "已请求发送");
});

test("every language words the results the server can answer with", () => {
  for (const [lang, pack] of Object.entries(packs())) {
    for (const key of ["tools_delete_done", "tools_delete_skipped", "tools_delete_failed", "settings_not_saved", "settings_not_saved_title", "video_recording", "video_recording_delete"]) {
      assert.ok(pack.strings[key], `${lang}.${key}`);
    }
    for (const code of ["DELETE_ENGAGED", "DELETE_STATE_UNKNOWN", "DELETE_INCOMPLETE", "PARAM_NOT_SAVED"]) {
      assert.equal(typeof pack.errorMessages[code], "function", `${lang}.${code}`);
    }
  }
});

test("a full disk is explained without the device's internal message", () => {
  const all = packs();
  assert.equal(all.ko.errorMessages.PARAM_NOT_SAVED("No space left on device (os error 28)"), "기기에 저장하지 못했습니다: 저장공간이 부족합니다");
  assert.equal(all.en.errorMessages.PARAM_NOT_SAVED(""), "The device did not save it");
});

test("settings a restore could not store are listed by name", async () => {
  const shown = [];
  const context = vm.createContext({
    window: {},
    getUIText: (_key, fallback, vars) => fallback.replace(/\{(\w+)\}/g, (_, name) => vars[name]),
    appAlert: async (message) => { shown.push(message); },
  });
  vm.runInContext(read("js/shared/api.js"), context);
  assert.equal(await context.showUnsavedSettings({ ok_cnt: 3, fail_cnt: 0, fails: [] }), false);
  assert.equal(await context.showUnsavedSettings(undefined), false);
  assert.equal(await context.showUnsavedSettings({ ok_cnt: 1, fail_cnt: 2, fails: [{ key: "A" }, { key: "B" }] }), true);
  assert.deepEqual(shown, ["1 saved, 2 could not be saved.\nA\nB"]);
});
