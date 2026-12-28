import assert from "node:assert/strict";
import { existsSync, readFileSync } from "node:fs";
import path from "node:path";
import { fileURLToPath } from "node:url";
import test from "node:test";
import { chromium } from "playwright-core";

const dir = path.resolve(fileURLToPath(new URL("../", import.meta.url)));
const executablePath = process.env.CHROMIUM_PATH || chromium.executablePath();
const skip = !existsSync(executablePath) && "Set CHROMIUM_PATH to run browser checks";
const evidence = process.env.TERMINAL_EVIDENCE_DIR;

async function open(browser, width, height, theme) {
  const page = await browser.newPage({ viewport: { width, height }, locale: "ko-KR", colorScheme: theme, reducedMotion: "reduce" });
  page.setDefaultTimeout(6000);
  await page.addInitScript(value => localStorage.setItem("carrot_web_theme", value), theme);
  const html = readFileSync(path.join(dir, "index.html"), "utf8").replace('id="carrotAssetManifest" type="application/json">',
    head => head + readFileSync(path.join(dir, "generated/asset-manifest.json"), "utf8"));
  await page.routeWebSocket("**/*", () => {});
  await page.route("**/*", route => {
    const { pathname } = new URL(route.request().url());
    if (pathname === "/") return route.fulfill({ contentType: "text/html", body: html });
    if (pathname.startsWith("/api/")) return route.fulfill({ json: { ok: true, state: "ok", jobs: [], values: {}, info: {} } });
    const file = path.join(dir, pathname);
    return existsSync(file) ? route.fulfill({ path: file }) : route.abort();
  });
  await page.goto("http://carrot.test/");
  await page.waitForFunction(() => document.querySelector("#nordicDeviceSettings")?.onclick);
  return page;
}

for (const [width, height] of [[1200, 900], [680, 840], [390, 844]]) for (const theme of ["light", "dark"]) {
  test(`terminal ${width}px ${theme}: the tab bar covers no control`, { skip }, async () => {
    const browser = await chromium.launch({ executablePath, args: ["--disable-gpu"] });
    try {
      const page = await open(browser, width, height, theme);
      await page.locator("#btnTools").click();
      await page.locator("#btnTerminal").click();
      await page.locator("#terminalKeys button").first().waitFor();
      await page.waitForFunction(() => !document.querySelector(".page-transitioning, .tab-enter")
        && document.getAnimations().every(a => a.effect.getTiming().iterations === Infinity || a.playState === "finished"));
      if (evidence) await page.screenshot({ path: path.join(evidence, `${width}-${theme}.png`) });
      const { bar, shell, head, output, controls } = await page.evaluate(() => {
        const box = el => { const r = el.getBoundingClientRect(); return { top: r.top, bottom: r.bottom, left: r.left, right: r.right, height: r.height }; };
        const shown = [...document.querySelectorAll("#pageTerminal button, #pageTerminal summary")].filter(el => el.checkVisibility());
        return {
          bar: box(document.querySelector("nav.topbar")),
          shell: box(document.querySelector(".terminal-shell")),
          head: box(document.querySelector(".terminal-head")),
          output: box([...document.querySelectorAll("#terminalScreen, #terminalXterm")].find(el => el.checkVisibility())),
          controls: shown.map(el => {
            const r = box(el);
            const points = [r.top + 2, (r.top + r.bottom) / 2, r.bottom - 2];
            return { id: el.id || el.dataset.key || el.className || el.tagName, ...r,
              clipped: el.scrollWidth > el.clientWidth + 1,
              reachable: points.every(y => el.contains(document.elementFromPoint((r.left + r.right) / 2, y))) };
          }),
        };
      });
      assert.equal(await page.locator(".terminal-head button").count(), 0);
      assert.deepEqual(await page.locator("#terminalMeta, #terminalSessionMeta").evaluateAll(els => els.map(el => el.checkVisibility())), [true, true]);
      assert.ok(output.top >= head.bottom - 0.5 && output.height > height / 3, "terminal output is covered or squeezed");
      assert.deepEqual(controls.filter(c => !c.reachable || c.clipped || c.left < 0 || c.right > width).map(c => c.id), []);
      assert.ok(shell.bottom <= bar.top + 0.5 || shell.top >= bar.bottom - 0.5, "terminal and tab bar overlap");
      assert.ok(shell.bottom <= height + 0.5, "terminal runs past the screen");
      const toastTop = await page.evaluate(() => parseFloat(getComputedStyle(document.querySelector(".app-toast-host")).top));
      const headBottom = await page.evaluate(() => document.querySelector(".terminal-head").getBoundingClientRect().bottom);
      assert.ok(toastTop >= headBottom, `a toast covers the connection status: ${toastTop} < ${headBottom}`);
    } finally {
      await browser.close();
    }
  });
}
