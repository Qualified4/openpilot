import assert from "node:assert/strict";
import { existsSync, readFileSync } from "node:fs";
import { fileURLToPath } from "node:url";
import test from "node:test";
import { chromium } from "playwright-core";

const root = new URL("../", import.meta.url);
const executablePath = process.env.CHROMIUM_PATH || chromium.executablePath();
const skip = !existsSync(executablePath) && "Set CHROMIUM_PATH to run browser checks";
const params = JSON.parse(readFileSync(new URL("../../carrot_settings.json", root))).params;
const menu = JSON.parse(readFileSync(new URL("src/features/settings/menu.json", root)));
const hidden = new Set(menu.flatMap(category => category.groups.filter(group => group.hidden).flatMap(group => group.params)));
const visibleParams = params.filter(p => !hidden.has(p.name));
const values = Object.fromEntries(params.map(p => [p.name, p.default]));

async function open(browser, width, height, reducedMotion = "no-preference") {
  const page = await browser.newPage({ viewport: { width, height }, locale: "ko-KR", colorScheme: "light", reducedMotion });
  const errors = [];
  page.on("pageerror", error => errors.push(error.message));
  const html = readFileSync(new URL("index.html", root), "utf8").replace('id="carrotAssetManifest" type="application/json">',
    match => match + readFileSync(new URL("generated/asset-manifest.json", root), "utf8"));
  await page.routeWebSocket("**/*", () => {});
  await page.route("**/*", async route => {
    const { pathname } = new URL(route.request().url());
    if (pathname === "/") return route.fulfill({ contentType: "text/html", body: html });
    if (pathname === "/api/settings/snapshot") {
      return route.fulfill({ json: { ok: true, settings: { items_by_group: { original: params } }, values } });
    }
    if (pathname === "/api/param_set") {
      const { name, value } = route.request().postDataJSON();
      return route.fulfill({ json: { ok: true, name, value } });
    }
    if (pathname.startsWith("/api/")) {
      return route.fulfill({ json: { ok: true, state: "ok", routes: [], videos: [], jobs: [], changes: [], values } });
    }
    const path = fileURLToPath(new URL("." + pathname, root));
    return existsSync(path) ? route.fulfill({ path }) : route.abort();
  });
  await page.goto("http://carrot.test/");
  await page.waitForFunction(() => window.CarrotTabMotion && window.CarrotNordicSettings && document.body.dataset.page);
  return { page, errors };
}

async function visit(page, name) {
  await page.evaluate(tab => showPage(tab), name);
  await page.waitForFunction(tab => document.body.dataset.page === tab && !document.querySelector(".page-transitioning, .tab-enter"), name);
  await page.evaluate(() => document.fonts.ready);
  await page.waitForTimeout(350);
}

/* Reads the key where it is painted now, against the chosen segment. */
function measure(selector) {
  const track = [...document.querySelectorAll(selector)].filter(el => el.offsetWidth).at(-1);
  const chosen = track.querySelector('[aria-selected="true"], [aria-pressed="true"], input:checked + span, .nav-btn.active');
  const box = track.getBoundingClientRect(), item = chosen.getBoundingClientRect();
  const thumb = track.querySelector(".tab-indicator");
  const style = thumb ? getComputedStyle(thumb) : getComputedStyle(track, "::before");
  const matrix = new DOMMatrix(style.transform);
  return {
    x: matrix.e, y: matrix.f, w: parseFloat(style.width), h: parseFloat(style.height),
    want: { x: item.left - box.left - track.clientLeft, y: item.top - box.top - track.clientTop, w: item.width, h: item.height },
    track: [box.width, box.height], radius: style.borderRadius, outer: getComputedStyle(track).borderRadius,
    items: [...track.children].filter(el => el !== thumb).map(el => el.getBoundingClientRect().width),
    duration: style.transitionDuration, itemFill: getComputedStyle(chosen).backgroundImage,
  };
}

function settled(m, id) {
  for (const key of ["x", "y", "w", "h"]) assert.ok(Math.abs(m[key] - m.want[key]) < 0.1, `${id} ${key} ${m[key]} != ${m.want[key]}`);
  assert.equal(m.itemFill, "none", id);
}

/* Clicks, then samples the painted key every frame until it rests. */
async function slide(page, selector, target, id) {
  const before = await page.evaluate(measure, selector);
  settled(before, id + " before");
  const frames = await page.evaluate(async ([source, selector, target]) => {
    const read = (0, eval)(`(${source})`);
    const track = [...document.querySelectorAll(selector)].filter(el => el.offsetWidth).at(-1);
    [...track.querySelectorAll(target)].at(-1).click();
    const out = [], start = performance.now();
    while (performance.now() - start < 500) {
      await new Promise(resolve => requestAnimationFrame(resolve));
      out.push(read(selector).x);
    }
    return out;
  }, [measure.toString(), selector, target]);
  const after = await page.evaluate(measure, selector);
  settled(after, id + " after");
  assert.ok(Math.abs(after.x - before.x) > 20, id + " chose another segment");
  assert.deepEqual(after.track, before.track, id + " track size");
  after.items.forEach((w, i) => assert.ok(Math.abs(w - before.items[i]) < 0.1, `${id} item ${i} ${before.items[i]} -> ${w}`));
  const low = Math.min(before.x, after.x) + 1, high = Math.max(before.x, after.x) - 1;
  return { between: frames.filter(x => x > low && x < high).length, after };
}

const cases = [
  ["tools", "#nordicThemeMode", 'input[value="dark"]'],
  ["logs", "#logsTabs", '[aria-selected="false"]'],
  ["setting", "#foldCategories", '[data-category="steer"]'],
  ["setting", "#settingScreenItems .setting-context__tabs", '[aria-selected="false"]'],
  ["setting", "#settingScreenItems .setting-segments", '[aria-pressed="false"]'],
];

async function prepare(page, name, selector) {
  await visit(page, name);
  if (selector.startsWith("#settingScreenItems")) {
    await page.evaluate(() => {
      const { group } = findSettingItemByName("TrafficLightDetectMode");
      return selectSettingDetail(group?.group || group, "TrafficLightDetectMode", false);
    });
    await page.waitForFunction(() => document.querySelector("#settingScreenItems .setting-segments")?.offsetWidth, null, { timeout: 5000 });
    await page.waitForTimeout(400);
  }
}

test("the chosen key glides between segments and rests exactly on the new one", { skip, timeout: 120000 }, async () => {
  const browser = await chromium.launch({ executablePath });
  try {
    for (const [width, height] of [[1200, 900], [680, 840], [390, 844]]) {
      for (const [name, selector, target] of cases) {
        const { page, errors } = await open(browser, width, height);
        await prepare(page, name, selector);
        const id = `${width} ${selector}`;
        const { between, after } = await slide(page, selector, target, id);
        assert.ok(between >= 3, `${id} painted ${between} frames on the way`);
        assert.equal(after.duration, "0.22s, 0.22s", id);
        assert.equal(parseFloat(after.outer) - parseFloat(after.radius), 4, id + " concentric corners");
        // A resize re-measures at once, without sliding.
        await page.setViewportSize({ width: width - 24, height });
        await page.evaluate(() => new Promise(done => requestAnimationFrame(() => requestAnimationFrame(done))));
        settled(await page.evaluate(measure, selector), id + " resized");
        assert.deepEqual(errors, [], id);
        await page.close();
      }
    }
  } finally { await browser.close(); }
});

test("the floating tab bar slides, and reduced motion jumps", { skip, timeout: 60000 }, async () => {
  const browser = await chromium.launch({ executablePath });
  try {
    const { page } = await open(browser, 680, 840);
    await visit(page, "setting");
    const moved = await slide(page, "nav.topbar", "#btnTools", "bar");
    assert.ok(moved.between >= 3, `bar painted ${moved.between} frames on the way`);
    await page.close();
    const calm = await open(browser, 680, 840, "reduce");
    await visit(calm.page, "tools");
    assert.equal((await slide(calm.page, "#nordicThemeMode", 'input[value="dark"]', "reduced")).between, 0);
    assert.equal((await slide(calm.page, "nav.topbar", "#btnSetting", "reduced bar")).between, 0);
  } finally { await browser.close(); }
});

test("every segmented setting fits its card and moves the key to the chosen option", { skip, timeout: 120000 }, async t => {
  const browser = await chromium.launch({ executablePath });
  try {
    for (const [width, height] of [[390, 844], [680, 840], [1200, 900]]) {
      const { page, errors } = await open(browser, width, height);
      await visit(page, "setting");
      const names = await page.evaluate(items => items.filter(p => getSettingControlConfig(p).kind === "segmented").map(p => p.name), visibleParams);
      assert.ok(names.includes("AutoNaviSpeedCtrlMode"));
      let count = 0;
      for (const name of names) {
        const id = width + " " + name;
        await page.evaluate(async name => {
          const { group } = findSettingItemByName(name);
          await selectSettingDetail(group?.group || group, name, false);
          await document.fonts.ready;
        }, name);
        const selector = `#settingScreenItems [data-setting-name="${name}"] .setting-segments`;
        const track = page.locator(selector);
        const result = await track.evaluate(el => {
          const card = el.closest(".settingTop").getBoundingClientRect();
          const box = el.getBoundingClientRect();
          const failures = [];
          if (!box.width || box.left < card.left - 1 || box.right > card.right + 1) failures.push("outside card");
          const buttons = [...el.querySelectorAll(".setting-segment")];
          if (buttons.some(b => b.textContent !== b.dataset.value) && Math.abs(box.width - card.width) > 1) failures.push("unused card width");
          for (const button of buttons) {
            const rect = button.getBoundingClientRect();
            if (button.scrollWidth > button.clientWidth || button.scrollHeight > button.clientHeight ||
                rect.left < box.left || rect.right > box.right || rect.top < box.top || rect.bottom > box.bottom ||
                getComputedStyle(button).wordBreak !== "keep-all") failures.push(button.textContent);
          }
          const target = buttons.filter(b => b.getAttribute("aria-pressed") === "false").at(-1);
          target.click();
          return { failures, count: buttons.length, value: target.dataset.value };
        });
        assert.deepEqual(result.failures, [], id);
        count += result.count;
        await page.waitForTimeout(300);
        assert.equal(await track.locator('[aria-pressed="true"]').getAttribute("data-value"), result.value, id);
        settled(await page.evaluate(measure, selector), id);
      }
      t.diagnostic(`${width}: ${names.length} settings, ${count} buttons`);
      assert.deepEqual(errors, []);
      await page.close();
    }
  } finally { await browser.close(); }
});

test("every Korean setting page has one line on its first card, a filled overview and named choices", { skip, timeout: 120000 }, async t => {
  const browser = await chromium.launch({ executablePath });
  try {
    await Promise.all([[390, 844], [680, 840], [1200, 900]].map(async ([width, height]) => {
      const { page, errors } = await open(browser, width, height);
      await visit(page, "setting");
      const result = await page.evaluate(async items => {
        const failures = [];
        let pages = 0, tallest = 0;
        const pick = items.filter(p => !p.detail_parent && p.name !== "SoundLanguageSetting"
          && getSettingDerivedModel().getGroupMeta(findSettingItemByName(p.name)?.group)?.category !== "EXCLUDED");
        for (const p of [...pick, items.find(item => item.name === "SoundLanguageSetting")]) {
          const { group } = findSettingItemByName(p.name);
          // Two settings are reached only by searching for them.
          settingInlineSearchQuery = p.search_only ? settingItemTitle(p) : "";
          await selectSettingDetail(p.search_only ? SETTING_INLINE_SEARCH_GROUP : group?.group || group, p.name, false);
          pages += 1;
          const card = document.querySelector(`#settingScreenItems [data-setting-name="${p.name}"]`);
          const lines = card.querySelectorAll(".setting-summary");
          const line = lines[0];
          const rows = line ? Math.round(line.getBoundingClientRect().height / parseFloat(getComputedStyle(line).lineHeight)) : 0;
          tallest = Math.max(tallest, rows);
          if (lines.length !== 1 || !/[가-힣]/.test(line.textContent) || line.scrollWidth > line.clientWidth) failures.push(p.name + " first card");
          if (rows > 2) failures.push(`${p.name} ${rows} rows`);
          if (!document.querySelector("#settingScreenItems .setting-overview__summary").textContent.trim()) failures.push(p.name + " overview");
          if (["segmented", "select"].includes(getSettingControlConfig(p).kind) && p.name !== "SoundLanguageSetting") {
            for (const value of getSettingOptionValues(p.name, getSettingControlConfig(p))) {
              if (/^-?\d+$/.test(getSettingOptionLabel(p.name, value))) failures.push(`${p.name} choice ${value}`);
            }
          }
          if (document.documentElement.scrollWidth > innerWidth) failures.push(p.name + " page width");
        }
        return { failures, pages, tallest };
      }, visibleParams);
      t.diagnostic(`${width}: ${result.pages} pages, at most ${result.tallest} lines`);
      assert.deepEqual(result.failures, []);
      assert.deepEqual(errors, []);
      await page.close();
    }));
  } finally { await browser.close(); }
});
