import assert from "node:assert/strict";
import { existsSync, readFileSync } from "node:fs";
import path from "node:path";
import { fileURLToPath } from "node:url";
import test from "node:test";
import { chromium } from "playwright-core";

const dir = path.resolve(fileURLToPath(new URL("../", import.meta.url)));
const executablePath = process.env.CHROMIUM_PATH || chromium.executablePath();
const skip = !existsSync(executablePath) && "Set CHROMIUM_PATH to run browser checks";
const items = { CRUISE: [{ name: "StopDistanceCarrot", group: "CRUISE", title: "정차 거리", min: 200, max: 1000, default: 600, unit: 1 }] };
const values = { StopDistanceCarrot: 600, DeviceType: "mici", DongleId: "a1b2c3d4e5f60718", HardwareSerial: "1a2b3c4d", LanguageSetting: "main_ko", SoftwareMenu: 0 };

async function open(browser, width, height) {
  const page = await browser.newPage({ viewport: { width, height }, locale: "ko-KR", reducedMotion: "reduce" });
  page.setDefaultTimeout(6000);
  const html = readFileSync(path.join(dir, "index.html"), "utf8").replace('id="carrotAssetManifest" type="application/json">',
    head => head + readFileSync(path.join(dir, "generated/asset-manifest.json"), "utf8"));
  await page.routeWebSocket("**/*", () => {});
  await page.route("**/*", route => {
    const { pathname } = new URL(route.request().url());
    if (pathname === "/") return route.fulfill({ contentType: "text/html", body: html });
    if (pathname === "/api/settings/snapshot") return route.fulfill({ json: { ok: true, settings: { items_by_group: items }, values } });
    if (pathname.startsWith("/api/")) return route.fulfill({ json: { ok: true, state: "ok", jobs: [], values, info: {} } });
    const file = path.join(dir, pathname);
    return existsSync(file) ? route.fulfill({ path: file }) : route.abort();
  });
  await page.goto("http://carrot.test/");
  await page.waitForFunction(() => document.querySelector("#nordicDeviceSettings")?.onclick);
  return page;
}
const at = page => page.evaluate(() => [CURRENT_PAGE, getCurrentSettingTab(), document.querySelector("nav [aria-current=page]").id]);

for (const [width, height] of [[1200, 900], [680, 840], [390, 844]]) {
  test(`device settings ${width}px: one card, and back returns to the device tab`, { skip }, async () => {
    const browser = await chromium.launch({ executablePath, args: ["--disable-gpu"] });
    try {
      const page = await open(browser, width, height);
      const split = width >= 850;
      // A driving setting's detail used to leave its one-card-per-setting style behind.
      await page.evaluate(() => document.getElementById("settingScreenItems").classList.add("setting-screen-items--detail"));
      await page.locator("#btnTools").click();
      await page.locator("#nordicDeviceSettings").click();
      await page.locator('[data-device-group="Device"]').click();
      await page.locator("#btnDeviceReboot").waitFor();
      const rows = await page.locator("#deviceItems .setting").evaluateAll(list => list.map(row => {
        const style = getComputedStyle(row);
        return [style.borderTopWidth, style.borderLeftWidth, style.borderTopLeftRadius].join(" ");
      }));
      assert.deepEqual([...new Set(rows)], ["0px 0px 0px", "1px 0px 0px"]);
      assert.deepEqual(await at(page), ["setting", "device", "btnTools"]);

      if (!split) await page.locator("#itemsTitle").click();
      assert.equal((await page.locator("#nordicSettingsBack").innerText()).trim(), "‹ 기기");
      await page.locator("#nordicSettingsBack").click();
      assert.equal((await at(page))[0], "tools");

      await page.locator("#nordicDeviceSettings").click();
      await page.locator("#deviceGroupList").waitFor();
      await page.locator("#btnSetting").click();
      await page.locator("#nordicMaster").waitFor();
      assert.deepEqual(await at(page), ["setting", "carrot", "btnSetting"]);
    } finally {
      await browser.close();
    }
  });
}
