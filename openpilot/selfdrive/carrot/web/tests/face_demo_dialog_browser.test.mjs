import assert from "node:assert/strict";
import { existsSync, mkdirSync, readFileSync } from "node:fs";
import path from "node:path";
import { fileURLToPath } from "node:url";
import test from "node:test";
import { chromium } from "playwright-core";
import { FACE_DEMO_ACTIONS } from "../src/features/tools/mici_face_demo.js";

const webRoot = fileURLToPath(new URL("../", import.meta.url));
const evidenceDir = process.env.FACE_DEMO_EVIDENCE_DIR;
const executablePath = process.env.CHROMIUM_PATH || chromium.executablePath();
const skip = !existsSync(executablePath) && "Set CHROMIUM_PATH to run browser checks";
const SIZES = [["desktop", 1200, 900], ["zfold8", 680, 840], ["mobile", 390, 844]];

async function openTools(browser, width, height, theme) {
  const context = await browser.newContext({ viewport: { width, height }, locale: "ko-KR", colorScheme: theme, reducedMotion: "reduce" });
  const page = await context.newPage();
  page.setDefaultTimeout(6000);
  const state = { onroad: "0", posted: [], errors: [] };
  page.on("pageerror", error => state.errors.push(error.message));
  await page.addInitScript(value => localStorage.setItem("carrot_web_theme", value), theme);
  await page.routeWebSocket("**/*", () => {});
  const manifest = readFileSync(path.join(webRoot, "generated/asset-manifest.json"), "utf8");
  const html = readFileSync(path.join(webRoot, "index.html"), "utf8")
    .replace('id="carrotAssetManifest" type="application/json">', match => match + manifest);
  await page.route("**/*", route => {
    const { pathname } = new URL(route.request().url());
    if (pathname === "/") return route.fulfill({ contentType: "text/html", body: html });
    if (pathname === "/api/mici_face_demo") {
      if (state.onroad === "1") return route.fulfill({ status: 409, json: { ok: false, error: "onroad" } });
      state.posted.push(route.request().postDataJSON().action);
      return route.fulfill({ json: { ok: true } });
    }
    if (pathname === "/api/tools/git_status") return route.fulfill({ json: { state: "ok", available: true, behind: 0, branch: "main", head: "1c530b542", staged_update: {} } });
    if (pathname.startsWith("/api/")) {
      return route.fulfill({ json: { ok: true, state: "connected", paired: true, jobs: [], routes: [], videos: [], pending: [], ready: true,
        values: { IsOnroad: state.onroad, DeviceType: "mici", LanguageSetting: "main_ko" }, info: { identity: { device_type: "mici" }, software: {} } } });
    }
    const file = path.join(webRoot, pathname);
    return existsSync(file) ? route.fulfill({ path: file }) : route.abort();
  });
  await page.goto("http://carrot.test/");
  await page.waitForFunction(() => window.CarrotToolsRuntime?.gitStatus?.state === "ok");
  await page.evaluate(() => window.showPage("tools"));
  await page.waitForFunction(() => document.body.dataset.page === "tools" && !document.querySelector(".page-transitioning, .tab-enter"));
  await page.waitForTimeout(500);
  return { context, page, state };
}

/** Viewport boxes of every card in the page body, plus the scroll position. */
const bodyLayout = page => page.evaluate(() => [
  window.scrollY,
  ...[...document.querySelectorAll("#pageTools .studio-bento > *")].map(card => {
    const { x, y, width, height } = card.getBoundingClientRect();
    return [x, y, width, height];
  }),
]);
const opened = page => page.waitForFunction(() => {
  const dialog = document.getElementById("appDialog");
  return dialog.classList.contains("is-open") && getComputedStyle(dialog.querySelector(".app-dialog__sheet")).opacity === "1";
});
const closed = page => page.waitForFunction(() => document.getElementById("appDialog").hidden);

test("the face demo opens over the device page without moving it, and every way out closes it", { skip, timeout: 110000 }, async () => {
  if (evidenceDir) mkdirSync(evidenceDir, { recursive: true });
  const browser = await chromium.launch({ executablePath });
  try {
    for (const [name, width, height] of SIZES) {
      for (const theme of ["light", "dark"]) {
        const label = `${name}-${theme}`;
        const { context, page, state } = await openTools(browser, width, height, theme);
        const button = page.locator("#pageTools .fold-demo");
        const before = await bodyLayout(page);
        assert.ok(before.length > 5, label);

        const exits = [
          () => page.keyboard.press("Escape"),
          () => page.mouse.click(width / 2, 4),
          () => page.click("#appDialogClose"),
        ];
        for (const leave of exits) {
          await button.click();
          await opened(page);
          assert.deepEqual(await bodyLayout(page), before, `${label} open`);
          await leave();
          await closed(page);
          assert.deepEqual(await bodyLayout(page), before, `${label} closed`);
        }

        await button.click();
        await opened(page);
        await page.waitForFunction(() => document.querySelector("#miciFaceDemoStatus").textContent === "오프로드 대기 중");
        const view = await page.evaluate(() => {
          const sheet = document.querySelector("#appDialog .app-dialog__sheet");
          const groups = sheet.querySelector(".mici-face-demo__groups");
          const box = el => { const { left, top, right, bottom } = el.getBoundingClientRect(); return { left, top, right, bottom }; };
          const outer = box(sheet);
          const fixed = ["#appDialogClose", "#btnMiciFaceDemoStop", "#miciFaceDemoStatus", ".mici-face-demo__subtitle"].map(s => box(sheet.querySelector(s)));
          return {
            outer,
            inside: fixed.every(b => b.left >= outer.left && b.right <= outer.right && b.top >= outer.top && b.bottom <= outer.bottom),
            scrolls: groups.scrollHeight > groups.clientHeight,
            apart: box(sheet.querySelector("#btnMiciFaceDemoStop")).top - box(groups).bottom,
            clipped: [...sheet.querySelectorAll("button, .mici-face-demo__groupTitle")].filter(el => el.offsetParent && el.scrollWidth > el.clientWidth + 1).length,
            sideways: groups.scrollWidth - groups.clientWidth,
            title: document.getElementById("appDialogTitle").textContent,
            actions: [...sheet.querySelectorAll(".mici-face-demo__chip")].map(chip => chip.dataset.faceDemoAction),
            tucked: document.querySelector(".is-tucked") !== null,
          };
        });
        assert.equal(view.title, "캐빈 시연");
        assert.deepEqual(view.actions, [...FACE_DEMO_ACTIONS], label);
        assert.ok(view.inside && view.scrolls, `${label} ${JSON.stringify(view.outer)}`);
        assert.ok(view.apart >= 0, `${label} ends the demo from the footer, away from Close`);
        assert.equal(view.clipped + view.sideways, 0, label);
        assert.ok(view.outer.left >= 0 && view.outer.top >= 0 && view.outer.right <= width && view.outer.bottom <= height, label);
        if (width <= 640) {
          assert.deepEqual([view.outer.left, view.outer.right, view.outer.bottom], [0, width, height], `${label} is a bottom sheet`);
          assert.ok(view.tucked, `${label} tab bar`);
        } else assert.ok(Math.abs(view.outer.left + view.outer.right - width) <= 1, `${label} is centered`);
        if (evidenceDir) await page.screenshot({ path: path.join(evidenceDir, `${label}.png`) });

        if (label === "mobile-light") {
          for (const action of FACE_DEMO_ACTIONS) {
            await page.click(`[data-face-demo-action="${action}"]`);
            await page.waitForFunction(id => document.querySelector(`[data-face-demo-action="${id}"]`).getAttribute("aria-pressed") === "true", action);
          }
          assert.match(await page.textContent("#miciFaceDemoStatus"), /^재생 중: /);
          await page.click("#btnMiciFaceDemoStop");
          await page.waitForFunction(() => document.querySelector("#miciFaceDemoStatus").textContent === "시연 종료됨");
          assert.deepEqual(state.posted, [...FACE_DEMO_ACTIONS, "stop"]);

          state.onroad = "1";
          await page.click('[data-face-demo-action="tap_wink"]');
          await page.locator("#miciFaceDemoOnroadNotice").waitFor();
          assert.equal(await page.locator(".mici-face-demo__chip:enabled, #btnMiciFaceDemoStop:enabled").count(), 0);
          state.onroad = "0";
          await page.locator("#miciFaceDemoOnroadNotice").waitFor({ state: "hidden" });
          assert.equal(await page.locator(".mici-face-demo__chip:disabled").count(), 0);
        }
        if (label === "desktop-light") {
          await page.keyboard.press("Escape");
          await closed(page);
          await page.evaluate(() => window.showPage("home"));
          await page.locator("#pageHome .fold-demo:visible").first().click();
          await opened(page);
          assert.equal(await page.evaluate(() => document.body.dataset.page), "home", "the home button opens it in place");
        }
        assert.deepEqual(state.errors, [], label);
        await context.close();
      }
    }
  } finally {
    await browser.close();
  }
});
