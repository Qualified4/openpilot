import assert from "node:assert/strict";
import { existsSync, readFileSync } from "node:fs";
import path from "node:path";
import { fileURLToPath } from "node:url";
import test from "node:test";
import { chromium } from "playwright-core";

const webRoot = fileURLToPath(new URL("../", import.meta.url));
const executablePath = process.env.CHROMIUM_PATH || chromium.executablePath();
const skip = !existsSync(executablePath) && "Set CHROMIUM_PATH to run browser checks";
const FILLED = ["#nordicLiveDrive", "#nordicHomeLogs", "#sendAllPending", '#dashcamDetail [data-action="upload-route-unuploaded"]', "#nordicDeviceUpdate"];
const KEYS = ["#nordicCheckUpdate", "#sendAllDashcam", '#dashcamDetail [data-action="upload-route-all"]', '#dashcamDetail [data-action="play"]',
  '[data-action="select-route"]', '[data-action="route-menu"]', "#pageTools .fold-demo", "#btnDeviceInfo", "#btnSettingFabProfileAdd"];

test("labelled buttons share one shape and two faces on every tab", { skip, timeout: 60000 }, async () => {
  const manifest = readFileSync(path.join(webRoot, "generated/asset-manifest.json"), "utf8");
  const html = readFileSync(path.join(webRoot, "index.html"), "utf8")
    .replace('id="carrotAssetManifest" type="application/json">', match => match + manifest);
  const route = "100--abcdef";
  const routes = [{ route, segmentCount: 3, segmentFolders: [0, 1, 2].map(i => `${route}--${i}`),
    routeStartEpoch: 1797721200, routeEndEpoch: 1797721380, road_viewer: { paired: true, total_segments: 3, uploaded_segments: 1 } }];
  const browser = await chromium.launch({ executablePath });
  try {
    for (const [width, height] of [[1200, 900], [680, 840], [390, 844]]) for (const theme of ["light", "dark"]) {
      const label = `${width} ${theme}`;
      const page = await browser.newPage({ viewport: { width, height }, locale: "ko-KR", colorScheme: theme, reducedMotion: "reduce" });
      page.setDefaultTimeout(6000);
      await page.addInitScript(value => localStorage.setItem("carrot_web_theme", value), theme);
      await page.routeWebSocket("**/*", () => {});
      await page.route("**/*", request => {
        const { pathname } = new URL(request.request().url());
        if (pathname === "/") return request.fulfill({ contentType: "text/html", body: html });
        if (pathname === "/api/tools/git_status") return request.fulfill({ json: { state: "ok", available: true, behind: 0, branch: "main", head: "1c530b542", staged_update: {} } });
        if (pathname.startsWith("/api/")) return request.fulfill({ json: { ok: true, state: "connected", paired: true, jobs: [], ready: true,
          routes, total: 1, videos: [], values: { IsOnroad: "0", DeviceType: "mici", LanguageSetting: "main_ko" }, info: { identity: { device_type: "mici" }, software: {} } } });
        const file = path.join(webRoot, pathname);
        return existsSync(file) ? request.fulfill({ path: file }) : request.abort();
      });
      await page.goto("http://carrot.test/");
      await page.waitForFunction(() => window.CarrotToolsRuntime?.gitStatus?.state === "ok");
      const seen = {};
      for (const tab of ["home", "setting", "logs", "tools"]) {
        await page.evaluate(name => window.showPage(name), tab);
        await page.waitForFunction(name => document.body.dataset.page === name && !document.querySelector(".page-transitioning, .tab-enter"), tab);
        const measure = async () => Object.assign(seen, await page.evaluate(selectors => Object.fromEntries(selectors.flatMap(selector => {
          const button = [...document.querySelectorAll(selector)].find(el => el.checkVisibility());
          if (!button) return [];
          const css = getComputedStyle(button);
          const range = document.createRange();
          range.selectNodeContents(button);
          const [text, box] = [range.getBoundingClientRect(), button.getBoundingClientRect()];
          return [[selector, { shape: [box.height, css.borderRadius, css.fontSize, css.fontWeight], face: css.backgroundImage,
            fits: text.left >= box.left && text.right <= box.right, skew: Math.abs(text.left - box.left - (box.right - text.right)), after: getComputedStyle(button, "::after").content }]];
        })), [...FILLED, ...KEYS]));
        if (tab === "logs") {
          await page.locator('#dashcamRoutes [data-action="toggle-route"]').first().waitFor();
          await measure();
          await page.locator('#dashcamRoutes button[data-action="toggle-route"]').first().click();
          await page.locator('#dashcamDetail [data-action="select-route"]').waitFor();
          await page.mouse.move(0, 0);
        }
        await measure();
      }
      assert.deepEqual(Object.keys(seen).sort(), [...FILLED, ...KEYS].sort(), label);
      for (const [selector, button] of Object.entries(seen)) {
        assert.deepEqual(button.shape, [44, "12px", "14px", "600"], `${label} ${selector}`);
        assert.ok(button.fits, `${label} ${selector} label`);
        assert.equal(button.after, "none", `${label} ${selector} carries no trailing mark`);
      }
      for (const selector of ["#nordicHomeLogs", "#nordicCheckUpdate", "#nordicDeviceUpdate"]) assert.ok(seen[selector].skew <= 1, `${label} ${selector} is centered`);
      for (const group of [FILLED, KEYS]) assert.equal(new Set(group.map(selector => seen[selector].face)).size, 1, `${label} ${group[0]}`);
      assert.notEqual(seen[FILLED[0]].face, seen[KEYS[0]].face);
      await page.close();
    }
  } finally {
    await browser.close();
  }
});
