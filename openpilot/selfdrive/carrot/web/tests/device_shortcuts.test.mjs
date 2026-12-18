import assert from "node:assert/strict";
import { readFileSync } from "node:fs";
import test from "node:test";

const html = readFileSync(new URL("../index.html", import.meta.url), "utf8");

test("device shortcuts precede maintenance and use the existing controls exactly once", () => {
  const start = html.indexOf('class="device-shortcuts"');
  const end = html.indexOf('class="v2-device-grid"');
  assert.ok(start > html.indexOf('id="pageTools"') && start < end);
  const shortcuts = html.slice(start, end);
  assert.doesNotMatch(shortcuts, /<details|onclick=/);
  const ids = ["btnTerminal", "btnToolsWebSettings", "nordicDeviceSettings", "btnDeviceInfo", "btnReboot"];
  assert.deepEqual([...shortcuts.matchAll(/<button [^>]*id="([^"]+)"/g)].map(m => m[1]), ids);
  for (const id of ids) assert.equal(html.split('id="' + id + '"').length, 2);
  for (const id of ["updateCard", "btnUpdateReboot", "nordicPowerOff", "btnDeleteLogs", "btnDeleteVideos"]) {
    assert.ok(html.indexOf('id="' + id + '"') > end);
  }
});
