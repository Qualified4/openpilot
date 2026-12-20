import assert from "node:assert/strict";
import { existsSync, mkdirSync, readFileSync, writeFileSync } from "node:fs";
import path from "node:path";
import { fileURLToPath } from "node:url";
import test from "node:test";
import { chromium } from "playwright-core";

const root = new URL("../", import.meta.url);
const webRoot = path.resolve(fileURLToPath(root));
const baseWebRoot = process.env.WEB_BASE ? path.resolve(process.env.WEB_BASE) : null;
const evidenceDir = process.env.LIGHT_PALETTE_EVIDENCE_DIR ? path.resolve(process.env.LIGHT_PALETTE_EVIDENCE_DIR) : null;
const executablePath = process.env.CHROMIUM_PATH || chromium.executablePath();
const launchOpts = {
  executablePath,
  args: [
    "--disable-gpu",
    "--disable-gpu-compositing",
    "--disable-software-rasterizer",
    "--disable-accelerated-2d-canvas",
    "--num-raster-threads=1",
    "--force-color-profile=srgb",
    "--disable-lcd-text",
  ],
};
const skip = !process.env.CHROMIUM_PATH && !existsSync(executablePath) && "Set CHROMIUM_PATH to run browser checks";

const params = JSON.parse(readFileSync(new URL("../../carrot_settings.json", root), "utf8")).params;
const itemsByGroup = {};
const values = {};
for (const p of params) {
  const g = p.group || "original";
  (itemsByGroup[g] ||= []).push(p);
  values[p.name] = p.default;
}

const sampleRoutes = Array.from({ length: 4 }, (_, i) => {
  const route = `0000010${i}--abcdef1234`;
  return {
    route,
    segmentCount: 6,
    segmentFolders: Array.from({ length: 6 }, (_, j) => `${route}--${j}`),
    routeStartEpoch: 1797721200 - i * 3600,
    routeEndEpoch: 1797721560 - i * 3600,
    road_viewer: { paired: true, total_segments: 6, uploaded_segments: 6 },
  };
});

const gitBase = {
  state: "ok",
  available: true,
  behind: 0,
  branch: "ccnc-hda1-rust",
  head: "1c530b542",
  staged_update: {},
};

function parseRgba(str) {
  const m = String(str || "").match(/rgba?\(\s*([\d.]+)[,\s]+([\d.]+)[,\s]+([\d.]+)(?:\s*[,/]\s*([\d.]+))?\s*\)/i);
  if (!m) return null;
  return { r: Number(m[1]), g: Number(m[2]), b: Number(m[3]), a: m[4] === undefined ? 1 : Number(m[4]) };
}

function composite(fg, bg) {
  const a = fg.a;
  return {
    r: fg.r * a + bg.r * (1 - a),
    g: fg.g * a + bg.g * (1 - a),
    b: fg.b * a + bg.b * (1 - a),
    a: 1,
  };
}

function relLuminance({ r, g, b }) {
  const lin = c => {
    const x = c / 255;
    return x <= 0.04045 ? x / 12.92 : ((x + 0.055) / 1.055) ** 2.4;
  };
  return 0.2126 * lin(r) + 0.7152 * lin(g) + 0.0722 * lin(b);
}

function contrastRatio(c1, c2) {
  const l1 = relLuminance(c1);
  const l2 = relLuminance(c2);
  return (Math.max(l1, l2) + 0.05) / (Math.min(l1, l2) + 0.05);
}

async function openApp(browser, dir, width, height, { theme = "light", colorScheme = theme, emptyLogs = false, git = gitBase } = {}) {
  const isMobile = width < 768;
  const context = await browser.newContext({
    viewport: { width, height },
    deviceScaleFactor: 1,
    locale: "ko-KR",
    timezoneId: "Asia/Seoul",
    colorScheme,
    isMobile,
    hasTouch: isMobile,
    reducedMotion: "reduce",
  });
  const page = await context.newPage();
  const origClose = page.close.bind(page);
  page.close = async () => { await origClose(); await context.close(); };
  const errors = [];
  page.on("pageerror", e => errors.push(e.message));
  const manifestPath = path.join(dir, "generated/asset-manifest.json");
  assert.ok(existsSync(manifestPath), `Missing asset-manifest.json in ${dir}`);
  const manifest = readFileSync(manifestPath, "utf8");
  const html = readFileSync(path.join(dir, "index.html"), "utf8")
    .replace('id="carrotAssetManifest" type="application/json">', m => m + manifest);

  await page.addInitScript(themeVal => {
    try {
      if (themeVal === "auto") localStorage.removeItem("carrot_web_theme");
      else localStorage.setItem("carrot_web_theme", themeVal);
    } catch {}
    const keyboard = new EventTarget();
    keyboard.boundingRect = { height: 0 };
    Object.defineProperty(navigator, "virtualKeyboard", { value: keyboard });
  }, theme);

  let inflight = 0;
  let lastDone = Date.now();
  await page.clock.setFixedTime(new Date("2026-12-20T00:00:00Z"));
  await page.routeWebSocket("**/*", () => {});
  await page.route("**/*", async route => {
    inflight++;
    try {
      const { pathname } = new URL(route.request().url());
      if (pathname === "/") return await route.fulfill({ contentType: "text/html", body: html });
      if (pathname === "/api/road-viewer/status") return await route.fulfill({ json: { state: "connected", paired: true, pending_segments: 0 } });
      if (pathname === "/api/tools/git_status") return await route.fulfill({ json: git });
      if (pathname === "/api/settings/snapshot") return await route.fulfill({ json: { ok: true, settings: { items_by_group: itemsByGroup }, values } });
      if (pathname === "/api/dashcam/routes") {
        const list = emptyLogs ? [] : sampleRoutes;
        return await route.fulfill({ json: { ok: true, routes: list, total: list.length } });
      }
      if (pathname === "/api/dashcam/storage") {
        return await route.fulfill({ json: { ok: true, used_bytes: 28e9, total_bytes: 64e9, percent: 44 } });
      }
      if (pathname === "/api/screenrecord/videos") return await route.fulfill({ json: { ok: true, videos: [] } });
      if (pathname === "/api/terminal/status") return await route.fulfill({ json: { ok: true, running: false, pending: [] } });
      if (pathname.startsWith("/api/")) {
        return await route.fulfill({
          json: {
            ok: true,
            state: "connected",
            paired: true,
            jobs: [],
            ready: true,
            car_name: "Hyundai Sonata 2024-25",
            values: { ...values, GitBranch: git.branch, GitCommit: git.head, DeviceType: "mici", LanguageSetting: "main_ko", CarSelected3: "HYUNDAI SONATA (DN8) 2024-25" },
            info: {
              identity: { device_type: "mici", car_name: "Hyundai Sonata 2024-25" },
              software: { branch: git.branch, commit: git.head },
            },
          },
        });
      }
      const resolved = path.resolve(dir, "." + pathname);
      if (!resolved.startsWith(dir + path.sep) && resolved !== dir) return await route.abort();
      return existsSync(resolved) ? await route.fulfill({ path: resolved }) : await route.abort();
    } finally {
      inflight--;
      lastDone = Date.now();
    }
  });

  const waitQuiescent = async (minQuietMs = 180, since = 0) => {
    const deadline = Date.now() + 5000;
    while (Date.now() < deadline) {
      if (inflight === 0 && Date.now() - Math.max(lastDone, since) >= minQuietMs) return;
      await page.waitForTimeout(25);
    }
  };

  await page.goto("http://carrot.test/");
  page.setDefaultTimeout(6000);
  await page.waitForFunction(() =>
    window.CarrotToolsRuntime?.gitStatus?.state === "ok" &&
    Boolean(document.querySelector("#nordicHomeVersion")?.textContent?.trim()) &&
    document.querySelector("#userSystemTitle")?.textContent?.trim() !== "User / System"
  )
    .catch(err => {
      throw new Error(`${err.message} (pageerrors: ${JSON.stringify(errors)})`);
    });
  await waitQuiescent(200);
  await settle(page);
  return { page, errors, waitIdle: waitQuiescent };
}

async function settle(page) {
  await page.evaluate(() => new Promise(r => requestAnimationFrame(() => requestAnimationFrame(r))));
  await page.waitForFunction(() => {
    const running = document.getAnimations().filter(a => a.effect?.getTiming?.().iterations !== Infinity && a.playState !== "finished" && a.playState !== "idle");
    if (running.length > 0) return false;
    for (const el of document.querySelectorAll(".ui-stagger-item")) {
      const r = el.getBoundingClientRect();
      if (r.height === 0 || r.bottom <= 0 || r.top >= window.innerHeight + 48) continue;
      if (getComputedStyle(el).opacity !== "1") return false;
    }
    return true;
  });
  await page.evaluate(async () => {
    await document.fonts.ready;
    const imgs = [...document.images].filter(i => i.offsetWidth > 0 && !i.complete);
    await Promise.all(imgs.map(i => i.decode().catch(() => {})));
    const svgHrefs = [...new Set([...document.querySelectorAll("svg image")].map(i => i.getAttribute("href") || i.getAttribute("xlink:href")).filter(Boolean))];
    await Promise.all(svgHrefs.map(src => new Promise(res => {
      const img = new Image();
      img.onload = img.onerror = () => res();
      img.src = src;
    })));
    const finiteAnims = document.getAnimations().filter(a => a.effect?.getTiming?.().iterations !== Infinity);
    await Promise.all(finiteAnims.map(a => a.finished.catch(() => {})));
    void document.body.offsetHeight;
    await new Promise(r => requestAnimationFrame(() => requestAnimationFrame(r)));
  });
}

async function visit(page, tab, waitIdle) {
  const startedAt = Date.now();
  await page.evaluate(name => window.showPage(name), tab);
  await page.waitForFunction(name => document.body.dataset.page === name && !document.querySelector(".page-transitioning, .tab-enter"), tab);
  if (tab === "setting") {
    await page.waitForFunction(() => document.querySelectorAll("#nordicMaster button").length > 0);
  } else if (tab === "logs") {
    await page.waitForFunction(() => {
      if (document.querySelector(".dashcam-route-card, .logs-empty-state") === null) return false;
      const pending = document.querySelector("#pendingTotal")?.textContent?.trim();
      if (!pending || pending === "—" || pending.includes("불러오는 중") || pending.includes("Loading")) return false;
      for (const img of document.querySelectorAll("#pageLogs .logs-lazy-img")) {
        const r = img.getBoundingClientRect();
        if (r.width === 0 || r.height === 0 || r.bottom <= 0 || r.top >= window.innerHeight) continue;
        if (img.hasAttribute("data-src") || getComputedStyle(img).opacity !== "1") return false;
      }
      return true;
    });
  } else if (tab === "tools") {
    await page.waitForFunction(() => {
      if (!document.querySelector("#updateCard")?.textContent?.trim()) return false;
      if (document.querySelector("#userSystemTitle")?.textContent?.trim() === "User / System") return false;
      const loading = window.getUIText?.("loading", "Loading…") || "Loading…";
      const isPending = v => !v || v === "—" || v === loading || v === "불러오는 중..." || v === "불러오는 중…" || v === "Loading…" || v === "Loading...";
      const net = document.querySelector("#deviceNetwork")?.textContent?.trim();
      const rv = document.querySelector("#deviceRvStatus")?.textContent?.trim();
      if (isPending(net) || isPending(rv)) return false;
      for (const g of document.querySelectorAll("#pageTools .tools-group")) {
        if (g.hidden || g.classList.contains("hidden")) continue;
        const r = g.getBoundingClientRect();
        if (r.height === 0 || r.bottom <= 0 || r.top >= window.innerHeight + 48) continue;
        if (!g.classList.contains("ui-stagger-item")) return false;
        if (getComputedStyle(g).opacity !== "1") return false;
        if (g.getAnimations().some(a => a.playState !== "finished" && a.playState !== "idle")) return false;
      }
      return true;
    });
  }
  if (waitIdle) await waitIdle(260, startedAt);
  else await page.waitForTimeout(260);
  await page.waitForFunction(() => {
    const running = document.getAnimations().filter(a => a.effect?.getTiming?.().iterations !== Infinity && a.playState !== "finished" && a.playState !== "idle");
    if (running.length > 0) return false;
    for (const el of document.querySelectorAll(".ui-stagger-item")) {
      const r = el.getBoundingClientRect();
      if (r.height === 0 || r.bottom <= 0 || r.top >= window.innerHeight + 48) continue;
      if (getComputedStyle(el).opacity !== "1") return false;
    }
    const ind = document.querySelector("nav.topbar .tab-indicator");
    const active = document.querySelector("nav.topbar .nav-btn.active");
    if (ind && active && getComputedStyle(ind).display !== "none" && !ind.hidden) {
      const ir = ind.getBoundingClientRect();
      const ar = active.getBoundingClientRect();
      if (ir.width > 0 && (Math.abs(ir.left - ar.left) > 0.05 || Math.abs(ir.width - ar.width) > 0.05)) return false;
    }
    return true;
  });
  await settle(page);
}

async function diffPngBuffers(page, bufA, bufB) {
  const b64A = bufA.toString("base64");
  const b64B = bufB.toString("base64");
  return page.evaluate(async ([a, b]) => {
    const load = src => new Promise((res, rej) => {
      const img = new Image();
      img.onload = () => res(img);
      img.onerror = rej;
      img.src = "data:image/png;base64," + src;
    });
    const [imgA, imgB] = await Promise.all([load(a), load(b)]);
    if (imgA.width !== imgB.width || imgA.height !== imgB.height) {
      return { widthA: imgA.width, heightA: imgA.height, widthB: imgB.width, heightB: imgB.height, diffPixels: -1 };
    }
    const cA = document.createElement("canvas");
    cA.width = imgA.width;
    cA.height = imgA.height;
    const ctxA = cA.getContext("2d");
    ctxA.drawImage(imgA, 0, 0);
    const dA = ctxA.getImageData(0, 0, imgA.width, imgA.height).data;

    const cB = document.createElement("canvas");
    cB.width = imgB.width;
    cB.height = imgB.height;
    const ctxB = cB.getContext("2d");
    ctxB.drawImage(imgB, 0, 0);
    const dB = ctxB.getImageData(0, 0, imgB.width, imgB.height).data;

    let diffPixels = 0;
    let firstDiff = null;
    for (let i = 0; i < dA.length; i += 4) {
      if (dA[i] !== dB[i] || dA[i + 1] !== dB[i + 1] || dA[i + 2] !== dB[i + 2] || dA[i + 3] !== dB[i + 3]) {
        diffPixels++;
        if (!firstDiff) {
          const px = i / 4;
          const x = px % imgA.width;
          const y = Math.floor(px / imgA.width);
          const el = document.elementFromPoint(x, y);
          firstDiff = { x, y, base: [dA[i], dA[i + 1], dA[i + 2]], cur: [dB[i], dB[i + 1], dB[i + 2]], tag: el?.tagName, id: el?.id, cls: String(el?.className || "").slice(0, 60) };
        }
      }
    }
    return { width: imgA.width, height: imgA.height, diffPixels, firstDiff };
  }, [b64A, b64B]);
}

test("AC-2 & AC-3: light theme B-plan role tokens, computed colors, and WCAG contrast", { skip }, async t => {
  const browser = await chromium.launch(launchOpts);
  t.after(() => browser.close());
  const { page, errors } = await openApp(browser, webRoot, 1606, 880, { theme: "light" });

  // Verify root tokens and computed accent roles on Home
  const homeCheck = await page.evaluate(() => {
    const html = document.documentElement;
    const cs = el => getComputedStyle(el);
    const rootStyle = cs(html);
    const liveBtn = document.querySelector("#nordicLiveDrive");
    const logoPath = document.querySelector("#foldCarrot path:nth-of-type(2)");
    const activeTab = document.querySelector("nav.topbar .nav-btn.active");
    const indicator = document.querySelector("nav.topbar .tab-indicator");
    const indicatorBefore = indicator ? getComputedStyle(indicator, "::before") : null;
    return {
      theme: html.dataset.theme,
      accentColor: rootStyle.accentColor,
      tokens: {
        fill: rootStyle.getPropertyValue("--nordic-fill").trim(),
        fillBorder: rootStyle.getPropertyValue("--nordic-fill-border").trim(),
        onFill: rootStyle.getPropertyValue("--nordic-on-fill").trim(),
        ink: rootStyle.getPropertyValue("--nordic-ink").trim(),
        mark: rootStyle.getPropertyValue("--nordic-mark").trim(),
        tint: rootStyle.getPropertyValue("--nordic-tint").trim(),
        cardShadow: rootStyle.getPropertyValue("--nordic-card-shadow").trim(),
        mdPrimary: rootStyle.getPropertyValue("--md-primary").trim(),
        warning: rootStyle.getPropertyValue("--md-warning").trim(),
        warningStrong: rootStyle.getPropertyValue("--md-warning-strong").trim(),
      },
      liveBg: cs(liveBtn).backgroundColor,
      liveBorder: cs(liveBtn).borderTopColor,
      liveFg: cs(liveBtn).color,
      logoFill: logoPath ? cs(logoPath).fill : null,
      activeTabColor: cs(activeTab).color,
      indicatorBarBg: indicatorBefore ? indicatorBefore.backgroundColor : null,
    };
  });

  assert.equal(homeCheck.theme, "light");
  assert.equal(homeCheck.tokens.fill, "#ffab3d");
  assert.equal(homeCheck.tokens.fillBorder, "transparent");
  assert.equal(homeCheck.tokens.onFill, "#241805");
  assert.equal(homeCheck.tokens.ink, "#924400");
  assert.equal(homeCheck.tokens.mark, "#c56100");
  assert.equal(homeCheck.tokens.tint, "#fff1db");
  assert.equal(homeCheck.tokens.cardShadow, "none");
  assert.equal(homeCheck.tokens.mdPrimary, "#865403");
  assert.equal(homeCheck.tokens.warning, "#865403");
  assert.equal(homeCheck.tokens.warningStrong, "#865403");
  assert.equal(homeCheck.accentColor, "rgb(197, 97, 0)");
  assert.equal(homeCheck.liveBg, "rgb(255, 171, 61)");
  assert.equal(homeCheck.liveBorder, "rgba(0, 0, 0, 0)");
  assert.equal(homeCheck.liveFg, "rgb(36, 24, 5)");
  assert.equal(homeCheck.logoFill, "rgb(197, 97, 0)");
  assert.equal(homeCheck.activeTabColor, "rgb(146, 68, 0)");
  assert.equal(homeCheck.indicatorBarBg, "rgb(197, 97, 0)");

  // AC-3 contrast assertions
  const fill = parseRgba(homeCheck.liveBg);
  const onFill = parseRgba(homeCheck.liveFg);
  const ink = parseRgba(homeCheck.activeTabColor);
  const mark = parseRgba(homeCheck.logoFill);
  const white = { r: 255, g: 255, b: 255, a: 1 };
  const baseBg = { r: 244, g: 245, b: 247, a: 1 };
  const raisedBg = { r: 236, g: 238, b: 242, a: 1 };
  const lineBg = { r: 220, g: 224, b: 232, a: 1 };
  const tintBg = { r: 255, g: 241, b: 219, a: 1 };

  const btnContrast = contrastRatio(onFill, fill);
  assert.ok(Math.abs(btnContrast - 9.23) <= 0.02, `Expected filled button contrast ~9.23, got ${btnContrast.toFixed(2)}`);

  for (const [name, bg] of [["white", white], ["base", baseBg], ["raised", raisedBg], ["tint", tintBg]]) {
    const r = contrastRatio(ink, bg);
    assert.ok(r >= 4.5, `Ink contrast on ${name} must be >= 4.5, got ${r.toFixed(2)}`);
  }
  for (const [name, bg] of [["white", white], ["base", baseBg], ["raised", raisedBg], ["line", lineBg]]) {
    const r = contrastRatio(mark, bg);
    assert.ok(r >= 3.0, `Mark contrast on ${name} must be >= 3.0, got ${r.toFixed(2)}`);
  }

  // Verify Logs selected tab uses B-plan fill/on-fill (not #865403 brown)
  await visit(page, "logs");
  const logsTab = await page.evaluate(() => {
    const el = document.querySelector(".logs-tabs [aria-selected='true'], .logs-tabs .is-active");
    if (!el) return null;
    const s = getComputedStyle(el);
    return { bg: s.backgroundColor, fg: s.color };
  });
  if (logsTab) {
    assert.equal(logsTab.bg, "rgb(255, 171, 61)");
    assert.equal(logsTab.fg, "rgb(36, 24, 5)");
  }

  // Verify switch track, progress bar, telemetry graph preservation, and UI ink role split
  const syntheticCheck = await page.evaluate(() => {
    const host = document.createElement("div");
    host.style.position = "fixed";
    host.style.left = "-9999px";
    host.innerHTML = `
      <label class="c-switch"><input class="c-switch__input" type="checkbox" checked><span class="c-switch__track"></span></label>
      <div class="tools-progress"><div class="tools-progress__bar" style="width:50%"></div></div>
      <div class="dashcam-storage__fill" style="width:50%"></div>
      <div class="telemetry-graph" data-telemetry-tone="primary"></div>
      <button class="web-settings-nav__item is-active">당근네비</button>
    `;
    document.body.appendChild(host);
    const track = getComputedStyle(host.querySelector(".c-switch__track"));
    const bar = getComputedStyle(host.querySelector(".tools-progress__bar"));
    const storage = getComputedStyle(host.querySelector(".dashcam-storage__fill"));
    const graph = getComputedStyle(host.querySelector(".telemetry-graph"));
    const webNav = getComputedStyle(host.querySelector(".web-settings-nav__item"));
    const out = {
      bodyMdPrimary: getComputedStyle(document.body).getPropertyValue("--md-primary").trim(),
      switchBg: track.backgroundColor,
      switchBorder: track.borderTopColor,
      toolsBarBg: bar.backgroundColor,
      toolsBarBgImage: bar.backgroundImage,
      storageBg: storage.backgroundColor,
      graphColor: graph.getPropertyValue("--graph-color").trim(),
      webNavColor: webNav.color,
    };
    host.remove();
    return out;
  });
  assert.equal(syntheticCheck.bodyMdPrimary, "#924400");
  assert.equal(syntheticCheck.switchBg, "rgb(197, 97, 0)");
  assert.equal(syntheticCheck.switchBorder, "rgb(197, 97, 0)");
  assert.equal(syntheticCheck.toolsBarBg, "rgb(197, 97, 0)");
  assert.equal(syntheticCheck.toolsBarBgImage, "none");
  assert.equal(syntheticCheck.storageBg, "rgb(197, 97, 0)");
  assert.equal(syntheticCheck.graphColor, "#865403");
  assert.equal(syntheticCheck.webNavColor, "rgb(146, 68, 0)");

  // Scan all 4 tabs for any remaining #865403 (rgb(134, 84, 3)) across color/fill/stroke/background/border
  for (const tab of ["home", "setting", "logs", "tools"]) {
    await visit(page, tab);
    const brownHits = await page.evaluate(() => {
      const hits = [];
      const props = ["color", "backgroundColor", "borderTopColor", "borderRightColor", "borderBottomColor", "borderLeftColor", "fill", "stroke"];
      for (const el of document.querySelectorAll("*")) {
        const r = el.getBoundingClientRect();
        if (r.width === 0 || r.height === 0) continue;
        for (const pseudo of [null, "::before", "::after"]) {
          const s = getComputedStyle(el, pseudo);
          if (pseudo && (s.content === "none" || s.content === "")) continue;
          for (const prop of props) {
            if (s[prop] === "rgb(134, 84, 3)") {
              hits.push({ tag: el.tagName, id: el.id, cls: String(el.className).slice(0, 60), pseudo, prop });
            }
          }
        }
      }
      return hits;
    });
    assert.deepEqual(brownHits, [], `Found unexpected #865403 brown style on tab ${tab}`);
  }
  await visit(page, "tools");
  const groupTitleColor = await page.evaluate(() => getComputedStyle(document.querySelector("#userSystemTitle")).color);
  assert.equal(groupTitleColor, "rgb(146, 68, 0)");

  // Verify search input focus ring uses B-plan ink (#924400 80%) and has no #865403 brown leak
  await visit(page, "home");
  await page.locator(".nordic-search-trigger >> visible=true").first().click();
  const searchInput = page.locator("#hybridSearchPanel input[type='search'], #hybridSearchPanel input").first();
  await searchInput.waitFor({ state: "visible" });
  await searchInput.focus();
  await settle(page);
  const searchFocus = await page.evaluate(() => {
    const input = document.querySelector("#hybridSearchPanel input[type='search'], #hybridSearchPanel input");
    const rootRing = getComputedStyle(document.documentElement).getPropertyValue("--focus-ring-color").trim();
    const outline = input ? getComputedStyle(input).outlineColor : "";
    const brownHits = [];
    for (const el of document.querySelectorAll("#hybridSearchPanel, #hybridSearchPanel *")) {
      const r = el.getBoundingClientRect();
      if (!r.width || !r.height) continue;
      const s = getComputedStyle(el);
      for (const prop of ["color", "backgroundColor", "borderTopColor", "outlineColor"]) {
        if (s[prop] === "rgb(134, 84, 3)" || s[prop] === "rgba(134, 84, 3, 0.8)") {
          brownHits.push({ tag: el.tagName, id: el.id, prop, val: s[prop] });
        }
      }
    }
    return { rootRing, outline, brownHits };
  });
  assert.ok(!searchFocus.outline.includes("134, 84, 3"), `Search focus outline must not use #865403: ${searchFocus.outline}`);
  assert.deepEqual(searchFocus.brownHits, [], `Found #865403 in focused search panel: ${JSON.stringify(searchFocus.brownHits)}`);

  assert.deepEqual(errors, []);
});

test("AC-4: light theme cards have box-shadow: none + visible opaque borders, while floating elements keep shadows", { skip }, async t => {
  const browser = await chromium.launch(launchOpts);
  t.after(() => browser.close());

  // Desktop 1606x880 card shadow + border audit
  const { page: desktop, errors: desktopErrors } = await openApp(browser, webRoot, 1606, 880, { theme: "light" });
  const cardSelectorsByTab = {
    home: ["#nordicHero", ".nordic-quick-value", ".fold-hardware", ".fold-services", ".nordic-unsent", "#nordicHomeUpdate"],
    tools: ["#pageTools .device-shortcuts > .btn", "#pageTools .v2-card", "#pageTools .fold-hardware", "#pageTools .fold-services"],
  };
  const checked = [];
  for (const [tab, selectors] of Object.entries(cardSelectorsByTab)) {
    await visit(desktop, tab);
    const results = await desktop.evaluate(sels => {
      const out = [];
      for (const sel of sels) {
        for (const el of document.querySelectorAll(sel)) {
          const r = el.getBoundingClientRect();
          if (r.width === 0 || r.height === 0) continue;
          const s = getComputedStyle(el);
          out.push({
            sel,
            id: el.id || "",
            boxShadow: s.boxShadow,
            borderTopWidth: s.borderTopWidth,
            borderTopColor: s.borderTopColor,
          });
        }
      }
      return out;
    }, selectors);
    assert.ok(results.length > 0, `Expected visible cards on ${tab}`);
    for (const item of results) {
      assert.equal(item.boxShadow, "none", `Card ${item.sel}#${item.id} on ${tab} must have box-shadow: none, got ${item.boxShadow}`);
      assert.ok(parseFloat(item.borderTopWidth) >= 1, `Card ${item.sel}#${item.id} must have >=1px border`);
      const borderColor = parseRgba(item.borderTopColor);
      assert.ok(borderColor && borderColor.a === 1, `Card ${item.sel}#${item.id} border must be opaque, got ${item.borderTopColor}`);
      checked.push(item);
    }
  }

  // Verify settings card tokens resolve to opaque border & shadow none
  await visit(desktop, "setting");
  const settingCardTokens = await desktop.evaluate(() => {
    const pageSetting = document.querySelector("#pageSetting");
    const s = getComputedStyle(pageSetting);
    const probe = document.createElement("div");
    probe.className = "setting-group-card";
    probe.style.position = "fixed";
    probe.style.left = "-9999px";
    pageSetting.appendChild(probe);
    const ps = getComputedStyle(probe);
    const out = {
      cardShadow: ps.boxShadow,
      cardBorderColor: ps.borderTopColor,
      cardBorderWidth: ps.borderTopWidth,
    };
    probe.remove();
    return out;
  });
  assert.equal(settingCardTokens.cardShadow, "none");
  assert.equal(settingCardTokens.cardBorderColor, "rgb(220, 224, 232)");
  assert.equal(settingCardTokens.cardBorderWidth, "1px");

  // Mobile 390x844: floating pill tab & notification sheet MUST keep shadows
  const { page: mobile, errors: mobileErrors } = await openApp(browser, webRoot, 390, 844, { theme: "light" });
  const mobileFloating = await mobile.evaluate(() => {
    const nav = document.querySelector("nav.topbar");
    const activeBtn = nav.querySelector(".nav-btn.active");
    return {
      navShadow: getComputedStyle(nav).boxShadow,
      activeColor: getComputedStyle(activeBtn).color,
      activeBg: getComputedStyle(activeBtn).backgroundColor,
    };
  });
  assert.notEqual(mobileFloating.navShadow, "none", "Floating pill tab must keep box-shadow");
  assert.equal(mobileFloating.activeColor, "rgb(146, 68, 0)");
  assert.equal(mobileFloating.activeBg, "rgb(255, 241, 219)");
  assert.ok(contrastRatio(parseRgba(mobileFloating.activeColor), parseRgba(mobileFloating.activeBg)) >= 4.5);

  await visit(mobile, "tools");
  const sheetShadow = await mobile.evaluate(() => {
    const dock = document.querySelector("#pageTools > .tools-console-dock");
    if (!dock) return null;
    dock.classList.add("tools-notifications--portrait");
    return getComputedStyle(dock).boxShadow;
  });
  if (sheetShadow !== null) {
    assert.notEqual(sheetShadow, "none", "Mobile notification sheet must keep box-shadow");
  }

  // Verify update-waiting card (behind: 3) keeps opaque #dce0e8 border & box-shadow: none, and filled buttons have no border
  const { page: updatePage, errors: updateErrors } = await openApp(browser, webRoot, 390, 844, {
    theme: "light",
    git: { ...gitBase, behind: 3 },
  });
  const updateCardCheck = await updatePage.evaluate(() => {
    const card = document.querySelector("#nordicHomeUpdate");
    const cs = getComputedStyle(card);
    const probe = document.createElement("div");
    probe.style.position = "fixed";
    probe.style.left = "-9999px";
    probe.innerHTML = `
      <button class="btn hybrid-primary">미전송 구간만 전송</button>
      <div class="tools-device-info"><div class="tools-device-info__list"></div></div>
    `;
    document.body.appendChild(probe);
    const hybridBtn = getComputedStyle(probe.querySelector(".hybrid-primary"));
    const infoList = getComputedStyle(probe.querySelector(".tools-device-info__list"));
    const out = {
      active: card.dataset.updateActive,
      boxShadow: cs.boxShadow,
      borderTopColor: cs.borderTopColor,
      hybridBtnBg: hybridBtn.backgroundColor,
      hybridBtnBorder: hybridBtn.borderTopColor,
      infoListBorder: infoList.borderTopColor,
    };
    probe.remove();
    return out;
  });
  assert.equal(updateCardCheck.active, "true");
  assert.equal(updateCardCheck.boxShadow, "none");
  assert.equal(updateCardCheck.borderTopColor, "rgb(220, 224, 232)");
  assert.equal(updateCardCheck.hybridBtnBg, "rgb(255, 171, 61)");
  assert.equal(updateCardCheck.hybridBtnBorder, "rgba(0, 0, 0, 0)");
  assert.equal(updateCardCheck.infoListBorder, "rgb(220, 224, 232)");
  await updatePage.close();

  assert.deepEqual(desktopErrors, []);
  assert.deepEqual(mobileErrors, []);
  assert.deepEqual(updateErrors, []);
});

test("AC-5 & AC-6: dark theme pixel-identical to BASE and 0px geometry/overflow shift across 4 viewports x 4 tabs", { skip }, async t => {
  const viewports = [[390, 844], [555, 732], [820, 900], [1606, 880]];
  const tabs = ["home", "setting", "logs", "tools"];
  const report = { darkPixelDiffs: [], geometryDiffs: [], overflows: [] };

  // 1. Light theme overflow & geometry check across 4 viewports x 4 tabs
  const lightBrowser = await chromium.launch(launchOpts);
  t.after(() => lightBrowser.close());
  for (const [w, h] of viewports) {
    const curLight = await openApp(lightBrowser, webRoot, w, h, { theme: "light" });
    const baseLight = baseWebRoot ? await openApp(lightBrowser, baseWebRoot, w, h, { theme: "light" }) : null;

    for (const tab of tabs) {
      await visit(curLight.page, tab);
      const curGeo = await curLight.page.evaluate(() => {
        const overflow = document.documentElement.scrollWidth - window.innerWidth;
        const rects = {};
        for (const el of document.querySelectorAll("nav.topbar .nav-btn, #nordicHero, #nordicLiveDrive, .nordic-quick-value, .nordic-unsent, #nordicHomeUpdate, #updateCard, .device-shortcuts > .btn")) {
          const r = el.getBoundingClientRect();
          if (r.width === 0 || r.height === 0) continue;
          const key = el.id || el.dataset.page || el.dataset.nordicSetting || el.textContent?.trim().slice(0, 20);
          rects[key] = [Math.round(r.x), Math.round(r.y), Math.round(r.width), Math.round(r.height)];
        }
        return { overflow, rects };
      });
      assert.equal(curGeo.overflow, 0, `Horizontal overflow ${curGeo.overflow}px on light ${w}x${h} ${tab}`);
      report.overflows.push({ viewport: `${w}x${h}`, tab, overflow: curGeo.overflow });

      if (baseLight) {
        await visit(baseLight.page, tab);
        const baseGeo = await baseLight.page.evaluate(() => {
          const rects = {};
          for (const el of document.querySelectorAll("nav.topbar .nav-btn, #nordicHero, #nordicLiveDrive, .nordic-quick-value, .nordic-unsent, #nordicHomeUpdate, #updateCard, .device-shortcuts > .btn")) {
            const r = el.getBoundingClientRect();
            if (r.width === 0 || r.height === 0) continue;
            const key = el.id || el.dataset.page || el.dataset.nordicSetting || el.textContent?.trim().slice(0, 20);
            rects[key] = [Math.round(r.x), Math.round(r.y), Math.round(r.width), Math.round(r.height)];
          }
          return rects;
        });
        assert.deepEqual(curGeo.rects, baseGeo, `Geometry shift on light ${w}x${h} ${tab}`);
        report.geometryDiffs.push({ viewport: `${w}x${h}`, tab, shiftPx: 0 });
      }
    }
    await curLight.page.close();
    if (baseLight) await baseLight.page.close();
  }
  await lightBrowser.close();

  // 2. Dark theme pixel-for-pixel comparison vs BASE using symmetric clean browser processes
  // Chromium 1248 compositing nondeterminism on nav.topbar backdrop-filter (54px on identical CUR vs CUR with identical innerHTML; 0px with backdrop-filter disabled; evidence: impl/repeat/nondeterminism-820-tools.txt).
  if (baseWebRoot) {
    const captureBackdropStyles = async page => page.evaluate(() => {
      const items = [];
      for (const el of document.querySelectorAll("*")) {
        const cs = getComputedStyle(el);
        const bf = cs.backdropFilter || "none";
        const wbf = cs.webkitBackdropFilter || "none";
        if (bf !== "none" || wbf !== "none" || el.matches("nav.topbar")) {
          const r = el.getBoundingClientRect();
          if (r.width === 0 && r.height === 0 && !el.matches("nav.topbar")) continue;
          items.push({
            selector: el.id ? `#${el.id}` : `${el.tagName.toLowerCase()}.${[...el.classList].sort().join(".")}`,
            backdropFilter: bf,
            webkitBackdropFilter: wbf,
            backgroundColor: cs.backgroundColor,
          });
        }
      }
      return items;
    });
    const disableNavBackdropOnce = async page => {
      await page.addStyleTag({ content: "nav.topbar { backdrop-filter: none !important; -webkit-backdrop-filter: none !important; }" });
      await settle(page);
    };
    const captureBackdropForDir = async (b, dir) => {
      const out = {};
      for (const [w, h] of viewports) {
        const { page, waitIdle } = await openApp(b, dir, w, h, { theme: "dark" });
        for (const tab of tabs) {
          await visit(page, tab, waitIdle);
          out[`${w}x${h}:${tab}`] = await captureBackdropStyles(page);
        }
        await page.close();
      }
      {
        const { page, waitIdle } = await openApp(b, dir, 390, 844, { theme: "auto", colorScheme: "dark" });
        await waitIdle();
        out["390x844-auto-dark:home"] = await captureBackdropStyles(page);
        await page.close();
      }
      return out;
    };
    const captureDarkShotsForDir = async (b, dir) => {
      const shots = {};
      for (const [w, h] of viewports) {
        const { page, waitIdle } = await openApp(b, dir, w, h, { theme: "dark" });
        await disableNavBackdropOnce(page);
        for (const tab of ["home", "setting", "logs"]) {
          if (tab !== "home") await visit(page, tab, waitIdle);
          shots[`${w}x${h}:${tab}`] = await page.screenshot({ animations: "disabled" });
        }
        await page.close();

        const toolsApp = await openApp(b, dir, w, h, { theme: "dark" });
        await disableNavBackdropOnce(toolsApp.page);
        await visit(toolsApp.page, "tools", toolsApp.waitIdle);
        shots[`${w}x${h}:tools`] = await toolsApp.page.screenshot({ animations: "disabled" });
        await toolsApp.page.close();
      }
      // Auto-dark + light -> dark return at 390x844
      {
        const { page, waitIdle } = await openApp(b, dir, 390, 844, { theme: "auto", colorScheme: "dark" });
        await waitIdle();
        await disableNavBackdropOnce(page);
        shots["390x844-auto-dark:home"] = await page.screenshot({ animations: "disabled" });
        await page.evaluate(() => window.setNordicThemeMode("light"));
        await settle(page);
        await page.evaluate(() => window.setNordicThemeMode("dark"));
        await settle(page);
        await visit(page, "tools", waitIdle);
        await visit(page, "home", waitIdle);
        shots["390x844-light-to-dark:home"] = await page.screenshot({ animations: "disabled" });
        await page.close();
      }
      // Interactive dark states at 1606x880: hover, active, focus-visible, disabled on key controls
      {
        const { page, waitIdle } = await openApp(b, dir, 1606, 880, { theme: "dark" });
        await waitIdle(200);
        await disableNavBackdropOnce(page);
        const live = page.locator("#nordicLiveDrive");
        const box = await live.boundingBox();
        await page.mouse.move(box.x + box.width / 2, box.y + box.height / 2);
        await settle(page);
        shots["1606x880-dark-hover:home-live"] = await page.screenshot({ animations: "disabled" });

        await page.mouse.down();
        await settle(page);
        shots["1606x880-dark-active:home-live"] = await page.screenshot({ animations: "disabled" });
        await page.mouse.move(0, 0);
        await page.mouse.up();
        await settle(page);

        await page.keyboard.press("Tab");
        await page.evaluate(() => document.querySelector("#nordicLiveDrive").focus());
        await settle(page);
        shots["1606x880-dark-focus:home-live"] = await page.screenshot({ animations: "disabled" });

        await page.evaluate(() => { document.querySelector("#nordicLiveDrive").disabled = true; });
        await settle(page);
        shots["1606x880-dark-disabled:home-live"] = await page.screenshot({ animations: "disabled" });
        await page.evaluate(() => { document.querySelector("#nordicLiveDrive").disabled = false; });
        await settle(page);

        // Hover on inactive nav tab, setting switch, logs tab, tools shortcut
        const navBtn = page.locator("nav.topbar .nav-btn:not(.active)").first();
        await navBtn.hover();
        await settle(page);
        shots["1606x880-dark-hover:nav-tab"] = await page.screenshot({ animations: "disabled" });
        await page.mouse.move(0, 0);

        await visit(page, "setting", waitIdle);
        const sw = page.locator('#nordicMaster button[role="switch"]').first();
        if (await sw.count()) {
          await sw.hover();
          await settle(page);
          shots["1606x880-dark-hover:setting-switch"] = await page.screenshot({ animations: "disabled" });
          await page.mouse.move(0, 0);
        }

        await visit(page, "logs", waitIdle);
        const logsTab = page.locator(".logs-tabs button").first();
        if (await logsTab.count()) {
          await logsTab.hover();
          await settle(page);
          shots["1606x880-dark-hover:logs-tab"] = await page.screenshot({ animations: "disabled" });
          await page.mouse.move(0, 0);
        }

        await visit(page, "tools", waitIdle);
        const shortcut = page.locator("#pageTools .device-shortcuts > .btn").first();
        if (await shortcut.count()) {
          await shortcut.hover();
          await settle(page);
          shots["1606x880-dark-hover:tools-shortcut"] = await page.screenshot({ animations: "disabled" });
        }
        await page.close();
      }
      return shots;
    };

    const backdropBrowser = await chromium.launch(launchOpts);
    try {
      const curBackdrop = await captureBackdropForDir(backdropBrowser, webRoot);
      const baseBackdrop = await captureBackdropForDir(backdropBrowser, baseWebRoot);
      for (const key of Object.keys(baseBackdrop)) {
        assert.deepEqual(curBackdrop[key], baseBackdrop[key], `Dark backdrop-filter/background changed on ${key}`);
      }
    } finally {
      await backdropBrowser.close();
    }

    const darkBrowser = await chromium.launch(launchOpts);
    t.after(() => darkBrowser.close());
    const curShots = await captureDarkShotsForDir(darkBrowser, webRoot);
    const baseShots = await captureDarkShotsForDir(darkBrowser, baseWebRoot);

    const diffPage = await darkBrowser.newPage();
    for (const key of Object.keys(baseShots)) {
      const [vp, tab] = key.split(":");
      const diff = await diffPngBuffers(diffPage, baseShots[key], curShots[key]);
      assert.equal(diff.diffPixels, 0, `Dark pixel diff ${diff.diffPixels} on ${vp} ${tab}: ${JSON.stringify(diff.firstDiff)}`);
      report.darkPixelDiffs.push({ viewport: vp, tab, diffPixels: diff.diffPixels });
    }
    await diffPage.close();
    await darkBrowser.close();
  }

  if (evidenceDir) {
    mkdirSync(evidenceDir, { recursive: true });
    writeFileSync(path.join(evidenceDir, "browser-check-report.json"), JSON.stringify(report, null, 2));
  }
});
