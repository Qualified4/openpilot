import assert from "node:assert/strict";
import { readFileSync } from "node:fs";
import test from "node:test";

const html = readFileSync(new URL("../index.html", import.meta.url), "utf8");
const count = text => html.split(text).length - 1;

test("the device page shows every section and control exactly once", () => {
  const tools = html.slice(html.indexOf('id="pageTools"'), html.indexOf('id="pageBranch"'));
  const keys = tools.slice(tools.indexOf('class="bento-keys"'), tools.indexOf('class="v2-card bento-manage"'));
  assert.deepEqual([...keys.matchAll(/<button [^>]*id="([^"]+)"/g)].map(m => m[1]),
    ["btnTerminal", "nordicDeviceSettings", "btnToolsWebSettings", "btnReboot"]);
  for (const id of ["btnTerminal", "nordicDeviceSettings", "btnToolsWebSettings", "btnReboot", "btnDeviceInfo", "externalModelLibrary",
    "nordicDeviceRoadViewer", "miciFaceDemoCard", "nordicDeviceProfiles", "nordicThemeMode", "deviceNetwork", "updateCard",
    "btnUpdateReboot", "nordicPowerOff", "btnDeleteLogs", "btnDeleteVideos"]) {
    assert.equal(count(`id="${id}"`), 1, id);
    assert.ok(tools.includes(`id="${id}"`), id);
  }
  for (const part of ["fold-demo", "fold-egpu", "fold-vpn", ">Road Viewer<"]) assert.equal(tools.split(part).length, 2, part);
  assert.doesNotMatch(tools, /fold-model|class="fold-device"/);
});

test("device section titles sit inside their cards", () => {
  const titles = [...html.matchAll(/<section class="v2-card[^>]*>\s*<h3 class="bento-title"/g)];
  assert.equal(titles.length, count('class="bento-title"'));
  assert.equal(titles.length, 7);
});
