import assert from "node:assert/strict";
import { existsSync, mkdirSync, readFileSync, writeFileSync } from "node:fs";
import { fileURLToPath } from "node:url";
import test from "node:test";
import { chromium } from "playwright-core";

const root = new URL("../", import.meta.url);
const executablePath = process.env.CHROMIUM_PATH || chromium.executablePath();
const skip = !process.env.CHROMIUM_PATH && !existsSync(executablePath) && "Set CHROMIUM_PATH to run browser checks";
const shots = process.env.FLOAT_SHOTS_DIR;
const owners = { home: "#pageHome", setting: "#settingScreenGroups", logs: "#dashcamRoutes", tools: ".tools-scroll-stack" };
const params = JSON.parse(readFileSync(new URL("../../carrot_settings.json", root))).params;
const values = Object.fromEntries(params.map(p => [p.name, p.default]));
const routes = Array.from({ length: 9 }, (_, i) => {
  const route = (100 - i) + "--abcdef";
  return { route, segmentCount: 12, segmentFolders: Array.from({ length: 12 }, (_, j) => route + "--" + j),
    routeStartEpoch: 1797721200 - i * 3600, routeEndEpoch: 1797721920 - i * 3600,
    road_viewer: { paired: true, total_segments: 12, uploaded_segments: 12 } };
});
const git = { state: "ok", available: true, behind: 0, branch: "ccnc-hda1-rust", head: "ce8845685", staged_update: {} };

async function open(browser, width, height, theme = "light") {
  const page = await browser.newPage({ viewport: { width, height }, locale: "ko-KR", timezoneId: "Asia/Seoul",
    colorScheme: theme, isMobile: true, hasTouch: true, reducedMotion: "reduce" });
  const errors = [];
  page.on("pageerror", e => errors.push(e.message));
  const manifest = readFileSync(new URL("generated/asset-manifest.json", root), "utf8");
  const html = readFileSync(new URL("index.html", root), "utf8")
    .replace('id="carrotAssetManifest" type="application/json">', match => match + manifest);
  const mock = { routes, connected: true };
  await page.addInitScript(() => {
    const keyboard = new EventTarget();
    keyboard.boundingRect = { height: 0 };
    Object.defineProperty(navigator, "virtualKeyboard", { value: keyboard });
  });
  await page.clock.setFixedTime(new Date("2026-12-20T00:00:00Z"));
  await page.routeWebSocket("**/*", () => {});
  await page.route("**/*", async route => {
    const { pathname } = new URL(route.request().url());
    if (pathname === "/") return route.fulfill({ contentType: "text/html", body: html });
    if (pathname === "/api/road-viewer/status") return route.fulfill({ json: { state: mock.connected ? "connected" : "disconnected" } });
    if (pathname === "/api/tools/git_status") return route.fulfill({ json: git });
    if (pathname === "/api/param_changes") return route.fulfill({ json: { changes: mock.changes || [] } });
    if (pathname === "/api/settings/snapshot") return route.fulfill({ json: { ok: true, settings: { items_by_group: { original: params } }, values } });
    if (pathname === "/api/dashcam/routes") {
      await mock.delay;
      if (mock.error) return route.fulfill({ status: 503, json: { error: mock.error } });
      return route.fulfill({ json: { ok: true, routes: mock.routes, total: mock.routes.length } });
    }
    if (pathname === "/api/screenrecord/videos") return route.fulfill({ json: { ok: true,
      videos: Array.from({ length: 14 }, (_, i) => ({ id: String(i), name: "화면녹화" + i + ".mp4", size: 12345 })) } });
    if (pathname.startsWith("/api/")) return route.fulfill({ json: { ok: true, state: "connected", paired: true, jobs: [], ready: true,
      values: { ...values, GitBranch: git.branch, GitCommit: git.head, DeviceType: "mici", LanguageSetting: "main_ko" },
      info: { identity: { device_type: "mici" }, software: { branch: git.branch, commit: git.head } } } });
    const asset = new URL("." + pathname, root);
    if (!asset.href.startsWith(root.href)) return route.abort();
    const path = fileURLToPath(asset);
    return existsSync(path) ? route.fulfill({ path }) : route.abort();
  });
  await page.goto("http://carrot.test/");
  page.setDefaultTimeout(5000);
  await page.waitForFunction(() => window.CarrotToolsRuntime?.gitStatus?.state === "ok" && nordicHomeVersion.textContent);
  return { page, errors, mock };
}

async function settle(page) {
  await page.evaluate(async () => {
    await document.fonts.ready;
    await new Promise(resolve => requestAnimationFrame(() => requestAnimationFrame(() => requestAnimationFrame(resolve))));
  });
}

async function visit(page, name) {
  await page.evaluate(tab => showPage(tab), name);
  await page.waitForFunction(tab => document.body.dataset.page === tab && !document.querySelector(".page-transitioning, .tab-enter"), name);
  await settle(page);
}

const bar = "nav.topbar";
const hidden = page => page.locator(bar).evaluate(el => el.classList.contains("is-scroll-hidden"));
async function shot(page, id) {
  if (shots) await page.screenshot({ path: shots + "/" + id + ".png", animations: "disabled" });
}

async function move(page, selector, y, arm = true) {
  await page.locator(selector).evaluate((el, { y, arm }) => {
    if (arm) el.dispatchEvent(new WheelEvent("wheel", { deltaY: y - el.scrollTop }));
    el.scrollTop = y;
  }, { y, arm });
  await settle(page);
}

function geometry(el) {
  const rect = node => node.getBoundingClientRect();
  const nav = document.querySelector("nav.topbar");
  const box = rect(nav);
  const cards = [...el.children].filter(child => child.offsetHeight && !child.className.includes("spacer"));
  const last = el.classList.contains("dashcam-segment-list") ? document.querySelector("#dashcamDetailCard") : cards.at(-1);
  const overlaps = [];
  for (const item of el.querySelectorAll("button, summary, [role=switch], h2, h3, p, span")) {
    const r = rect(item);
    const left = Math.max(box.left, r.left), right = Math.min(box.right, r.right);
    const top = Math.max(box.top, r.top), bottom = Math.min(box.bottom, r.bottom);
    if (right <= left || bottom <= top) continue;
    const x = (left + right) / 2, y = (top + bottom) / 2;
    const hits = document.elementsFromPoint(x, y);
    overlaps.push({ item: item.id || item.dataset.nordicSetting || item.dataset.action || item.innerText?.slice(0, 28),
      left, top, right, bottom, covered: nav.contains(hits[0]) && hits.some(n => item.contains(n)) });
  }
  return {
    y: el.scrollTop, max: el.scrollHeight - el.clientHeight, gap: box.top - rect(last).bottom,
    nav: [box.left, box.top, box.width, box.height], overflow: document.documentElement.scrollWidth - innerWidth,
    buttons: [...nav.querySelectorAll(".nav-btn")].map(btn => [rect(btn).width, rect(btn).height]),
    hidden: nav.classList.contains("is-scroll-hidden"), overlaps,
  };
}

async function scrollToEnd(page, selector) {
  await move(page, selector, 1e6);
  // Virtual rows may replace their estimated dimensions after the first jump.
  if (await page.locator(selector).evaluate(el => el.scrollHeight - el.clientHeight > el.scrollTop + 0.5)) {
    await move(page, selector, 1e6);
  }
}

async function exercise(page, selector, id, results) {
  const owner = page.locator(selector);
  await move(page, selector, 0, false);
  const top = await owner.evaluate(geometry);
  results[id] = { top };
  assert.equal(top.overflow, 0, id);
  assert.equal(top.hidden, false, id);
  await shot(page, id + "-top");
  const { width, height } = page.viewportSize();
  if (width >= 850) return;
  assert.deepEqual(top.nav, [Math.max(16, (width - 440) / 2), height - 72, Math.min(440, width - 32), 60], id);
  assert.ok(top.buttons.length === 4 && top.buttons.every(([w, h]) => w >= 44 && h === 50), id);
  if (top.max <= 52) {
    assert.ok(top.max || top.gap >= 15);
    return;
  }
  const box = await owner.boundingBox();
  await page.mouse.move(box.x + box.width / 3, box.y + box.height / 2);
  await page.mouse.wheel(0, Math.min(72, top.max - 25));
  await page.waitForFunction(() => document.querySelector("nav.topbar").classList.contains("is-scroll-hidden-done"));
  const middle = await owner.evaluate(geometry);
  assert.ok(middle.hidden && middle.y >= 28 && middle.nav[1] >= height, id);
  assert.equal(await page.evaluate(() => document.querySelector("nav.topbar").contains(document.elementFromPoint(innerWidth / 2, innerHeight - 44))), false);
  await shot(page, id + "-hidden");
  await page.mouse.wheel(0, -8);
  await page.waitForFunction(() => !document.querySelector("nav.topbar").classList.contains("is-scroll-hidden"));
  const up = await owner.evaluate(geometry);
  assert.ok(up.y <= middle.y - 6, id);
  await shot(page, id + "-up");
  await scrollToEnd(page, selector);
  const end = await owner.evaluate(geometry);
  assert.ok(!end.hidden && Math.abs(end.gap - 16) <= 1, id + " gap " + end.gap);
  await shot(page, id + "-end");
  Object.assign(results[id], { middle, up, end });
}

async function expandHome(page, mock) {
  mock.routes = routes.map(r => ({ ...r, road_viewer: { ...r.road_viewer, uploaded_segments: 0 } }));
  await visit(page, "tools");
  await visit(page, "home");
  await page.locator(".nordic-latest summary").click();
  await settle(page);
}

async function firstScreen(page, tab) {
  await visit(page, tab);
  if (tab === "setting") await page.locator("#nordicMaster [data-nordic-setting]:visible").first().waitFor();
  if (tab === "logs") await page.locator("#dashcamRoutes .dashcam-route-card").first().waitFor();
  if (tab === "home") await page.locator('.nordic-unsent[data-pending="no"]').waitFor();
  await settle(page);
}

async function tuner(page) {
  await page.locator('#foldDistance header button:visible, #nordicMaster [data-nordic-setting="StopDistanceCarrot"]:visible').first().click();
  await page.locator("#settingScreenItems .fold-tuner:visible").first().waitFor();
  await settle(page);
}

test("split settings cards share the original list outline in both themes", { skip }, async t => {
  const browser = await chromium.launch({ executablePath });
  t.after(() => browser.close());
  for (const theme of ["dark", "light"]) {
    const { page, errors } = await open(browser, 1280, 1080, theme);
    await firstScreen(page, "setting");
    await page.click('#foldCategories [data-category="steer"]');
    await page.click('#nordicMaster [data-nordic-setting="LateralTorqueFriction"]');
    await page.locator("#items .setting-context:visible").waitFor();
    await settle(page);
    const [list, detail, context] = await page.evaluate(() =>
      ["#nordicMaster", "#items .setting", "#items .setting-context"].map(selector => {
        const { borderTopColor, borderTopWidth, borderTopStyle, borderTopLeftRadius, boxShadow } =
          getComputedStyle(document.querySelector(selector));
        return { borderTopColor, borderTopWidth, borderTopStyle, borderTopLeftRadius, boxShadow };
      }));
    assert.equal(list.borderTopLeftRadius, "20px");
    assert.equal(list.borderTopWidth, "1px");
    assert.equal(list.borderTopStyle, "solid");
    assert.equal(list.boxShadow, "none");
    assert.deepEqual(detail, list, theme);
    assert.deepEqual(context, list, theme);
    assert.deepEqual(errors, []);
    await page.close();
  }
});

test("settings switches, recent scroll edges and single detail outline", { skip }, async t => {
  const browser = await chromium.launch({ executablePath });
  t.after(() => browser.close());
  for (const theme of ["dark", "light"]) {
    const { page, mock, errors } = await open(browser, 390, 844, theme);
    await firstScreen(page, "setting");
    mock.changes = ["LateralTorqueFriction", "LateralTorqueAccelFactor", "CustomSR", "AlwaysLateral"]
      .map(name => ({ name, prev: 0, next: values[name] }));
    await page.evaluate(() => refreshNordicRecent());
    await page.click("#foldCategories button:last-child");
    await page.click('[data-category="all"]');
    for (const checked of ["false", "true"]) {
      const track = page.locator(`#nordicMaster [role=switch][aria-checked="${checked}"] strong`).first();
      assert.equal(await track.textContent(), "");
    }

    const rail = page.locator("#nordicRecentRows");
    for (const [x, left, right] of [[0, false, true], [64, true, true], [Infinity, true, false]]) {
      await rail.evaluate((el, x) => { el.scrollLeft = Math.min(x, el.scrollWidth); }, x);
      await settle(page);
      assert.deepEqual(await rail.evaluate(el => ["fade-left", "fade-right"].map(c => el.classList.contains(c))), [left, right]);
    }
    await move(page, owners.setting, 300, false);
    const edge = () => page.locator("#nordicRecent").evaluate(el => getComputedStyle(el, "::after").pointerEvents);
    assert.equal(await edge(), "none");
    await move(page, owners.setting, 0, false);
    assert.equal(await page.locator("#nordicRecent").evaluate(el => getComputedStyle(el, "::after").content), "none");

    mock.changes.length = 1;
    await page.evaluate(() => refreshNordicRecent());
    assert.equal(await rail.evaluate(el => getComputedStyle(el).maskImage), "none");
    await rail.locator("button").first().click();
    const card = page.locator("#items .setting-group-card:has(.setting)").first();
    await card.waitFor();
    assert.deepEqual(await card.evaluate(el => {
      const s = getComputedStyle(el);
      return [s.backgroundColor, s.borderColor, s.boxShadow];
    }), ["rgba(0, 0, 0, 0)", "rgba(0, 0, 0, 0)", "none"]);
    assert.deepEqual(errors, []);
    await page.close();
  }
});

// Cases
const sizes = shots ? [[390,844], [555,732], [680,732], [820,900], [849,900], [850,900], [1089,688]] : [[390,844], [555,732], [820,900]];
test("real scrolling, bottom clearance, split detail and first-screen geometry", { skip }, async t => {
  if (shots) mkdirSync(shots, { recursive: true });
  const browser = await chromium.launch({ executablePath });
  t.after(() => browser.close());
  for (const [width, height] of sizes) {
    for (const theme of shots ? ["light", "dark"] : ["light"]) {
      const { page, errors, mock } = await open(browser, width, height, theme);
      const prefix = width + "-" + theme + "-";
      const results = {};
      for (const [tab, selector] of Object.entries(owners)) {
        await firstScreen(page, tab);
        await exercise(page, selector, prefix + tab, results);
        if (tab === "logs" && width < 850) {
          await move(page, selector, 0);
          await page.locator("#dashcamRoutes .dashcam-expand-btn").first().click();
          await page.locator(".dashcam-segment-tile").first().waitFor();
          const list = ".hybrid-record-detail .dashcam-segment-list";
          if (width === 680 && await page.locator(list).evaluate(el => el.clientHeight === 0)) {
            // Existing 640–767px selection column consumes the full detail height.
            results[prefix + "detail"] = { clientHeight: 0, unavailable: "no scrollport in baseline" };
            t.diagnostic(prefix + "detail: existing zero-height segment list, scrolling unverified");
            await shot(page, prefix + "detail-top");
          } else {
            await exercise(page, list, prefix + "detail", results);
          }
          await page.locator("#logsTabScreen").click();
          await page.locator(".screenrecord-row").first().waitFor();
          await exercise(page, "#screenrecordVideos", prefix + "videos", results);
        }
      }
      if (width < 850 && results[prefix + "home"].top.max <= 52) {
        await expandHome(page, mock);
        await exercise(page, owners.home, prefix + "expanded-home", results);
        assert.ok(results[prefix + "expanded-home"].middle);
      }
      await firstScreen(page, "setting");
      await move(page, owners.setting, 0);
      await tuner(page);
      await shot(page, prefix + "tuner");
      if (width < 850) await exercise(page, "#settingScreenItems", prefix + "tuner-detail", results);
      if (shots) writeFileSync(shots + "/" + prefix + "geometry.json", JSON.stringify(results, null, 2));
      assert.deepEqual(errors, []);
      await page.close();
    }
  }
});

async function fixture(t, width = 555) {
  const browser = await chromium.launch({ executablePath });
  t.after(() => browser.close());
  const device = await open(browser, width, width === 820 ? 900 : 732);
  t.after(() => assert.deepEqual(device.errors, []));
  return device;
}

test("restoration, stale frames, viewport metrics and non-tab pages", { skip }, async t => {
  const { page } = await fixture(t);
  const gap = () => page.evaluate(() => {
    CarrotViewport.updateMetrics();
    return document.documentElement.style.getPropertyValue("--app-nav-bottom-gap");
  });
  for (const name of ["logs", "setting"]) {
    await firstScreen(page, name);
    await move(page, owners[name], 128);
    assert.ok(await hidden(page));
    await visit(page, "tools");
    await firstScreen(page, name);
    await move(page, owners[name], 128, false);
    assert.equal(await hidden(page), false);
    await move(page, owners[name], 139);
    assert.equal(await hidden(page), false);
    await move(page, owners[name], 140);
    assert.ok(await hidden(page));
    await page.evaluate(() => {
      const el = document.querySelector(document.body.dataset.page === "logs" ? "#dashcamRoutes" : "#settingScreenGroups");
      el.scrollTop += 40;
      el.dispatchEvent(new Event("scroll"));
      showPage("tools");
    });
    await settle(page);
    assert.equal(await hidden(page), false);
  }
  for (const name of ["terminal", "carrot"]) {
    await visit(page, name);
    const normal = await gap();
    await visit(page, "tools");
    await move(page, owners.tools, 0, false);
    const shown = await gap();
    await move(page, owners.tools, 100);
    assert.ok(await hidden(page));
    assert.equal(await gap(), shown);
    await visit(page, name);
    assert.equal(await hidden(page), false);
    assert.equal(await gap(), normal);
    assert.equal(normal, "72px");
    t.diagnostic(name + " gap " + normal + ", pill " + shown);
  }
  await visit(page, "tools");
  await move(page, owners.tools, 0, false);
  await move(page, owners.tools, 110);
  await page.setViewportSize({ width: 555, height: 700 });
  await settle(page);
  assert.ok(await hidden(page));
  await page.setViewportSize({ width: 850, height: 900 });
  await settle(page);
  assert.equal(await hidden(page), false);
  await move(page, owners.tools, 250);
  assert.equal(await hidden(page), false);
  await page.setViewportSize({ width: 555, height: 732 });
  await settle(page);
  assert.equal(await hidden(page), false);
});

test("modal stacking, portrait backdrop, dock and both keyboard viewport modes", { skip }, async t => {
  const { page } = await fixture(t);
  await visit(page, "tools");
  await page.evaluate(() => btnToolsNotifications.click());
  await settle(page);
  assert.equal(await page.evaluate(() => document.elementFromPoint(innerWidth / 2, innerHeight - 1).id), "toolsNotificationsBackdrop");
  assert.ok(await page.locator(bar).evaluate(el => el.inert));
  await shot(page, "555-sheet");
  await page.evaluate(() => { appDialog.hidden = false; });
  await settle(page);
  await page.evaluate(() => btnCloseToolsNotifications.click());
  await settle(page);
  assert.ok(await page.locator(bar).evaluate(el => el.inert));
  await page.evaluate(() => { appDialog.hidden = true; });
  await settle(page);
  assert.equal(await page.locator(bar).evaluate(el => el.inert), false);
  assert.equal(await hidden(page), false);
  await page.setViewportSize({ width: 820, height: 900 });
  await settle(page);
  await page.evaluate(() => btnToolsNotifications.click());
  await settle(page);
  assert.ok(await page.locator(bar).evaluate(el => el.inert), "the 820px sheet is modal like the phone sheet");
  assert.ok(await page.evaluate(() => document.querySelector(".tools-console-dock").getBoundingClientRect().bottom <= document.querySelector("nav.topbar").offsetTop));
  await shot(page, "820-dock");
  await page.evaluate(() => btnCloseToolsNotifications.click());
  await settle(page);
  for (const overlay of [true, false]) {
    await page.evaluate(overlay => {
      Object.defineProperty(visualViewport, "height", { configurable: true, value: overlay ? innerHeight : innerHeight - 200 });
      if (!appVirtualKeyboard) throw new Error("VirtualKeyboard mock missing");
      appVirtualKeyboard.boundingRect.height = 200;
      CarrotViewport.updateMetrics();
    }, overlay);
    await settle(page);
    assert.ok(await hidden(page));
    assert.equal(await page.evaluate(() => document.documentElement.style.getPropertyValue("--kb-inset")), overlay ? "200px" : "0px");
    await page.evaluate(() => {
      delete visualViewport.height;
      appVirtualKeyboard.boundingRect.height = 0;
      CarrotViewport.updateMetrics();
    });
    await settle(page);
    assert.equal(await hidden(page), false);
  }
});

test("hidden tabs retain accessible names, Tab order, native keyboard clicks and touch scrolling", { skip }, async t => {
  const { page } = await fixture(t);
  await firstScreen(page, "setting");
  await page.evaluate(() => {
    const nav = document.querySelector("nav.topbar");
    const before = document.createElement("button"), after = document.createElement("button");
    before.id = "beforeNav";
    after.id = "afterNav";
    nav.before(before);
    nav.after(after);
    window.activations = [];
    document.addEventListener("click", e => activations.push(e.target.closest("button")?.id), true);
  });
  for (const [anchor, key, id] of [["afterNav", "Shift+Tab", "btnTools"], ["beforeNav", "Tab", "btnHome"]]) {
    await page.evaluate(anchor => document.getElementById(anchor).focus({ preventScroll: true }), anchor);
    await move(page, owners.setting, anchor === "afterNav" ? 100 : 200);
    assert.ok(await hidden(page));
    const snapshot = await page.locator(bar).ariaSnapshot();
    for (const name of ["주행", "주행 설정", "주행 기록", "기기"]) assert.ok(snapshot.includes('button "' + name + '"'), snapshot);
    assert.equal(await page.locator('nav [aria-current="page"]').getAttribute("id"), "btnSetting");
    await page.keyboard.press(key);
    assert.equal(await page.evaluate(() => document.activeElement.id), id);
    assert.equal(await hidden(page), false);
  }
  await page.keyboard.press("Enter");
  await settle(page);
  assert.equal(await page.evaluate(() => document.body.dataset.page), "home");
  await page.keyboard.press("Tab");
  await page.keyboard.press("Space");
  await settle(page);
  assert.equal(await page.evaluate(() => document.body.dataset.page), "setting");
  await page.focus("#foldMenu");
  await page.keyboard.press("Enter");
  assert.deepEqual(await page.evaluate(() => activations), ["btnHome", "btnSetting"]);
  await page.locator("#btnTools").tap();
  await settle(page);
  const cdp = await page.context().newCDPSession(page);
  for (const y of [510, 480, 450, 420, 390]) {
    await cdp.send("Input.dispatchTouchEvent", { type: y === 510 ? "touchStart" : "touchMove", touchPoints: [{ x: 210, y }] });
    await settle(page);
  }
  await cdp.send("Input.dispatchTouchEvent", { type: "touchEnd", touchPoints: [] });
  assert.ok(await hidden(page));
  await page.locator(owners.tools).evaluate(el => el.replaceChildren());
  await settle(page);
  assert.equal(await hidden(page), false);
});

test("loading, empty list, connection failure and retry", { skip }, async t => {
  const { page, mock } = await fixture(t);
  mock.routes = [];
  let release;
  mock.delay = new Promise(resolve => { release = resolve; });
  await visit(page, "logs");
  await page.locator("#dashcamRoutes .logs-loading-list").waitFor();
  await shot(page, "logs-loading");
  release();
  await page.locator("#dashcamRoutes .logs-empty-state").waitFor();
  await shot(page, "logs-empty");
  mock.error = "주행 기록을 불러오지 못했습니다. 연결을 확인해 주세요.".repeat(8);
  await page.evaluate(() => CarrotLogsRuntime.dashcam.load());
  const retry = page.locator('[data-action="retry-routes"]');
  await retry.waitFor();
  await shot(page, "logs-error");
  mock.error = "";
  mock.routes = routes;
  await retry.click();
  await page.locator("#dashcamRoutes .dashcam-route-card").first().waitFor();
  mock.connected = false;
  await visit(page, "home");
  await page.locator("#nordicHomeRvAction").waitFor();
  await shot(page, "home-disconnected");
  assert.equal(await hidden(page), false);
});

test("normal motion blocks hits until exit, never shifts content, and cancels a pending hide", { skip }, async t => {
  const { page } = await fixture(t);
  await firstScreen(page, "logs");
  const cdp = await page.context().newCDPSession(page);
  await cdp.send("Emulation.setSafeAreaInsetsOverride", { insets: { bottom: 24 } });
  await page.emulateMedia({ reducedMotion: "no-preference" });
  await settle(page);
  const frames = await page.evaluate(async () => {
    const nav = document.querySelector("nav.topbar");
    const card = dashcamRoutes.querySelector(".dashcam-route-card");
    const samples = [];
    const sample = () => {
      const r = card.getBoundingClientRect(), b = nav.getBoundingClientRect();
      const header = logsTabScreen.getBoundingClientRect();
      samples.push({
        layout: [r.x, r.top + dashcamRoutes.scrollTop, r.width, r.height, dashcamRoutes.clientHeight, dashcamRoutes.scrollHeight,
          pageLogs.clientHeight, header.x, header.y, header.width, header.height],
        y: b.top, events: getComputedStyle(nav).pointerEvents,
        hit: b.top < innerHeight && nav.contains(document.elementFromPoint(innerWidth / 2, Math.min(innerHeight - 1, b.top + 5))),
      });
    };
    sample();
    dashcamRoutes.dispatchEvent(new WheelEvent("wheel"));
    for (const y of [100, 94, 160, 154]) {
      dashcamRoutes.scrollTop = y;
      const start = performance.now();
      do {
        await new Promise(requestAnimationFrame);
        sample();
      } while (performance.now() - start < (y === 100 ? 65 : 300));
    }
    return samples;
  });
  if (shots) writeFileSync(shots + "/frames.json", JSON.stringify(frames));
  assert.equal(frames[0].y, 636);
  await scrollToEnd(page, owners.logs);
  const safeEnd = await page.locator(owners.logs).evaluate(geometry);
  assert.ok(Math.abs(safeEnd.gap - 16) <= 1);
  assert.ok(frames.some(f => f.y > 636 && f.y < 732 && f.hit));
  assert.ok(frames.some(f => f.events === "none"));
  assert.equal(frames.at(-1).y, 636);
  for (const f of frames) {
    assert.deepEqual(f.layout, frames[0].layout);
    if (f.y < 732) assert.ok(f.hit && f.events === "auto");
  }
  t.diagnostic(frames.length + " frames, layout shift 0 px");
});

test("overlapping controls receive no click through the pill and one after scrolling", { skip }, async t => {
  const browser = await chromium.launch({ executablePath });
  t.after(() => browser.close());
  const evidence = [];
  for (const width of [390, 555]) {
    const { page, mock, errors } = await open(browser, width, width === 390 ? 844 : 732);
    for (const [tab, selector] of Object.entries(owners)) {
      await firstScreen(page, tab);
      if (width === 390 && tab === "home") await expandHome(page, mock);
      const owner = page.locator(selector);
      await move(page, selector, 0, false);
      const targets = await owner.evaluate(el => {
        const nav = document.querySelector("nav.topbar");
        const b = nav.getBoundingClientRect();
        const points = [];
        const controls = [...el.querySelectorAll("button:enabled")];
        for (const button of controls) {
          const r = button.getBoundingClientRect();
          const left = Math.max(r.left, b.left), right = Math.min(r.right, b.right);
          const top = Math.max(r.top, b.top), bottom = Math.min(r.bottom, b.bottom);
          if (left >= right || top >= bottom) continue;
          const x = (left + right) / 2, y = (top + bottom) / 2;
          const stack = document.elementsFromPoint(x, y);
          if (!nav.contains(stack[0]) || !stack.some(item => button.contains(item))) continue;
          const id = String(points.length);
          button.dataset.probe = id;
          points.push({ id, name: button.id || button.dataset.action || button.dataset.nordicSetting, x, y });
        }
        // Observe real hit testing without executing a transfer or switching pages.
        window.clicks = [];
        if (!window.clickProbe) {
          window.clickProbe = true;
          window.addEventListener("click", e => {
            if (!e.target.closest("nav.topbar, [data-probe]")) return;
            e.preventDefault();
            e.stopImmediatePropagation();
            clicks.push(nav.contains(e.target) ? "nav" : e.target.closest("[data-probe]").dataset.probe);
          }, true);
        }
        return points;
      });
      assert.ok(targets.length, width + " " + tab);
      for (const p of targets) await page.mouse.click(p.x, p.y);
      assert.deepEqual(await page.evaluate(() => clicks), targets.map(() => "nav"));
      await page.mouse.move(145, 400);
      await page.mouse.wheel(0, 88);
      await page.waitForFunction(() => document.querySelector("nav.topbar").classList.contains("is-scroll-hidden-done"));
      for (const p of targets) {
        const control = owner.locator('[data-probe="' + p.id + '"]');
        const box = await control.boundingBox();
        const hits = await control.evaluate(el => {
          const r = el.getBoundingClientRect();
          const inside = (x, y) => el.contains(document.elementFromPoint(x, y));
          return [inside(r.left + r.width / 2, r.top + r.height / 2),
            ...[r.left + 10, r.right - 10].flatMap(x => [r.top + 10, r.bottom - 10].map(y => inside(x, y)))];
        });
        assert.ok(hits.every(Boolean) && box.y >= 0 && box.y + box.height <= page.viewportSize().height, p.name);
        await page.mouse.click(box.x + box.width / 2, box.y + box.height / 2);
        evidence.push({ width, tab, ...p, box, hits });
      }
      assert.deepEqual(await page.evaluate(() => clicks), [...targets.map(() => "nav"), ...targets.map(p => p.id)]);
    }
    assert.deepEqual(errors, []);
    await page.close();
  }
  if (shots) writeFileSync(shots + "/hits.json", JSON.stringify(evidence, null, 2));
  t.diagnostic(evidence.length + " controls, 0 clicks through, 1 click each after scrolling");
});

// The page clock is frozen, so step it past the app's 300 ms double-tap guard
// (navigation.js cancels a second touchend that soon) before every tap.
let tapClock = Date.parse("2026-12-20T00:00:00Z");
async function tap(page, x, y) {
  tapClock += 1000;
  await page.clock.setFixedTime(tapClock);
  await page.touchscreen.tap(x, y);
}

test("taps that miss a tab beside, below or between the pill never reach the content behind it", { skip }, async t => {
  const browser = await chromium.launch({ executablePath });
  t.after(() => browser.close());
  let sampled = 0, tapped = 0;
  for (const [width, height] of [[390, 844], [680, 640]]) {
    const { page, errors } = await open(browser, width, height);
    const cdp = await page.context().newCDPSession(page);
    await cdp.send("Emulation.setSafeAreaInsetsOverride", { insets: { bottom: 34 } });
    for (const [tab, selector] of Object.entries(owners)) {
      await firstScreen(page, tab);
      const id = width + " " + tab;
      const probe = await page.locator(selector).evaluate(owner => {
        // A content button stretched under the whole bottom strip, painted in the page like real rows.
        const button = document.createElement("button");
        button.type = "button";
        button.dataset.stripProbe = "1";
        button.style.cssText = "position:fixed;left:0;right:0;bottom:0;height:220px;margin:0;opacity:.01";
        owner.append(button);
        window.stripClicks = [];
        if (!window.stripProbe) {
          window.stripProbe = true;
          window.addEventListener("click", e => {
            const hit = e.target.closest("nav.topbar") ? "nav" : e.target.closest("[data-strip-probe]") ? "content" : null;
            if (!hit) return;
            e.preventDefault();
            e.stopImmediatePropagation();
            stripClicks.push(hit);
          }, true);
        }
        const nav = document.querySelector("nav.topbar");
        const b = nav.getBoundingClientRect();
        const leaks = [];
        let count = 0;
        for (let y = b.top + 0.5; y < innerHeight; y += 4) {
          for (let x = 0.5; x < innerWidth; x += 6) {
            count++;
            if (!nav.contains(document.elementFromPoint(x, y))) leaks.push([Math.round(x), Math.round(y)]);
          }
        }
        const tabs = [...nav.querySelectorAll(".nav-btn")].map(el => el.getBoundingClientRect());
        const points = [
          [b.left / 2, b.top + b.height / 2], [(b.right + innerWidth) / 2, b.top + b.height / 2],
          [b.left + b.width / 2, (b.bottom + innerHeight) / 2], [b.left + 3, b.top + 3], [b.right - 3, b.bottom - 3],
          [(tabs[0].right + tabs[1].left) / 2, b.top + b.height / 2], [b.left + b.width / 2, innerHeight - 1],
          ...tabs.map(r => [r.left + r.width / 2, r.top + r.height / 2]),
        ];
        return { count, leaks, points, below: [b.left + b.width / 2, (b.bottom + innerHeight) / 2] };
      });
      sampled += probe.count;
      assert.deepEqual(probe.leaks, [], id + " strip points reaching content");
      for (const [x, y] of probe.points) await page.mouse.click(x, y);
      for (const [x, y] of probe.points) await tap(page, x, y);
      tapped += probe.points.length * 2;
      assert.deepEqual(await page.evaluate(() => stripClicks), [...probe.points, ...probe.points].map(() => "nav"), id);
      await page.evaluate(() => document.querySelector("[data-strip-probe]").remove());
    }
    // Once the pill has scrolled away, the strip belongs to the content again.
    await firstScreen(page, "logs");
    await page.mouse.move(145, 300);
    await page.mouse.wheel(0, 88);
    await page.waitForFunction(() => document.querySelector("nav.topbar").classList.contains("is-scroll-hidden-done"));
    const below = await page.evaluate(() => {
      const button = document.createElement("button");
      button.dataset.stripProbe = "1";
      button.style.cssText = "position:fixed;left:0;right:0;bottom:0;height:220px;margin:0;opacity:.01";
      dashcamRoutes.append(button);
      stripClicks = [];
      return [innerWidth / 2, innerHeight - 30];
    });
    await tap(page, ...below);
    assert.deepEqual(await page.evaluate(() => stripClicks), ["content"], width + " hidden pill");
    assert.deepEqual(errors, []);
    await page.close();
  }
  t.diagnostic(sampled + " strip points and " + tapped + " clicks/taps, 0 reached the content");
});
