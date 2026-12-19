import assert from "node:assert/strict";
import { readFileSync } from "node:fs";
import test from "node:test";
import { runInNewContext } from "node:vm";
import menu from "../src/features/settings/menu.json" with { type: "json" };
import { nordicSubgroups, subgroupLabel } from "../src/features/settings/nordic/display.js";

const read = path => readFileSync(new URL(`../${path}`, import.meta.url), "utf8");
const shell = read("index.html");
const css = read("css/pages/nordic.css");
const navigation = read("js/shared/ui/navigation.js");

function element() {
  const classes = new Set();
  const listeners = new Set();
  return {
    classes, listeners, style: {}, offsetWidth: 80, offsetHeight: 44, offsetLeft: 0, offsetTop: 4,
    clientLeft: 0, clientTop: 0, scrollLeft: 0, scrollTop: 0,
    getBoundingClientRect() {
      return { left: this.offsetLeft, top: this.offsetTop, width: this.offsetWidth, height: this.offsetHeight };
    },
    classList: {
      add: (...names) => names.forEach(name => classes.add(name)),
      remove: (...names) => names.forEach(name => classes.delete(name)),
      contains: name => classes.has(name),
    },
    addEventListener: (_, handler) => listeners.add(handler),
    removeEventListener: (_, handler) => listeners.delete(handler),
  };
}

function tabMotion({ reduced = false } = {}) {
  const timers = new Map();
  let nextTimer = 0;
  const root = {
    matchMedia: query => ({ matches: reduced && query.includes("prefers-reduced-motion") }),
    setTimeout: handler => { timers.set(++nextTimer, handler); return nextTimer; },
    clearTimeout: id => timers.delete(id),
  };
  root.globalThis = root;
  runInNewContext(read("js/shared/ui/tab_motion.js"), root);
  return { motion: root.CarrotTabMotion, timers };
}

test("a tab to the right enters from the right and a tab to the left from the left", () => {
  const { motion } = tabMotion();
  const order = ["home", "setting", "logs", "tools"];
  assert.equal(motion.direction(order, "home", "logs"), "forward");
  assert.equal(motion.direction(order, "tools", "setting"), "backward");
  assert.equal(motion.direction(order, "logs", "logs"), null);
  assert.equal(motion.direction(order, "carrot", "logs"), null);

  const page = element();
  assert.equal(motion.enter(page, "forward"), true);
  assert.deepEqual([...page.classes], ["tab-enter", "tab-enter--forward"]);
  assert.equal(motion.enter(page, "backward"), true);
  assert.deepEqual([...page.classes], ["tab-enter", "tab-enter--backward"]);
});

test("repeated taps restart one animation and the page is left clean when it ends", () => {
  const { motion, timers } = tabMotion();
  const page = element();
  for (const way of ["forward", "backward", "forward", "forward"]) motion.enter(page, way);
  assert.equal(page.listeners.size, 1);
  assert.equal(timers.size, 1);

  // An animation that ends on a child must not end the page's own.
  const [finish] = page.listeners;
  finish({ target: {} });
  assert.equal(page.classes.size, 2);
  finish({ target: page });
  assert.equal(page.classes.size, 0);
  assert.equal(page.listeners.size, 0);
  assert.equal(timers.size, 0);

  // Without an animationend the fallback timer cleans up instead.
  motion.enter(page, "backward");
  [...timers.values()][0]();
  assert.equal(page.classes.size, 0);
  assert.equal(page.listeners.size, 0);

  // A switch without a direction clears a running animation and adds none.
  motion.enter(page, "forward");
  assert.equal(motion.enter(page, null), false);
  assert.equal(page.classes.size, 0);
});

test("reduced motion skips the tab animation in script and in the stylesheet", () => {
  const { motion, timers } = tabMotion({ reduced: true });
  const page = element();
  assert.equal(motion.enter(page, "forward"), false);
  assert.equal(page.classes.size, 0);
  assert.equal(timers.size, 0);
  const reduced = css.slice(css.indexOf("@media (prefers-reduced-motion: reduce)"));
  assert.match(reduced, /\.tab-enter \{ animation: none; \}/);
  assert.match(reduced, /\.tab-indicator \{ transition: none; \}/);
});

test("tab motion is short, eased and limited to transform and opacity", () => {
  const { motion } = tabMotion();
  assert.ok(motion.DURATION_MS >= 140 && motion.DURATION_MS <= 180);
  assert.ok(motion.OFFSET_PX >= 12 && motion.OFFSET_PX <= 16);
  assert.equal(motion.EASING, "cubic-bezier(0.22, 1, 0.36, 1)");
  assert.match(css, new RegExp(`\\.tab-enter \\{ animation: nordicTabEnter ${motion.DURATION_MS}ms cubic-bezier\\(0\\.22, 1, 0\\.36, 1\\) both;`));
  assert.match(css, new RegExp(`\\.tab-enter--forward \\{ --tab-enter-x: ${motion.OFFSET_PX}px; \\}`));
  assert.match(css, new RegExp(`\\.tab-enter--backward \\{ --tab-enter-x: -${motion.OFFSET_PX}px; \\}`));
  const keyframes = css.slice(css.indexOf("@keyframes nordicTabEnter {") + 27, css.indexOf("#pageLogs .logs-panel { overflow-x: clip; }"));
  assert.deepEqual([...new Set(keyframes.match(/[a-z-]+(?=: )/g))].sort(), ["opacity", "transform"]);
  const indicator = css.slice(css.indexOf(".tab-indicator {"), css.indexOf(".tab-indicator[hidden]"));
  assert.match(indicator, /transition: transform 180ms cubic-bezier\(0\.22, 1, 0\.36, 1\);/);

  // Page tabs and the settings list ↔ detail slide both stay within 180 ms.
  assert.match(navigation, /window\.CarrotTabMotion\?\.enter\(PAGE_ELEMENTS\[page\], transition\);/);
  assert.match(navigation, /const SETTING_SCREEN_SLIDE_MS = 180;/);
  assert.match(read("src/features/logs/runtime.js"), /CarrotTabMotion\?\.enter\(panel, way\)/);
  assert.ok(shell.indexOf("/js/shared/ui/tab_motion.js") < shell.indexOf("/js/shared/ui/navigation.js"));
});

test("the tab bar indicator follows the active tab and first appears without sliding", () => {
  const { motion } = tabMotion();
  const indicator = Object.assign(element(), { hidden: true });
  const tabs = { home: Object.assign(element(), { offsetLeft: 8 }), logs: Object.assign(element(), { offsetLeft: 196, offsetWidth: 92 }) };
  let active = null;
  const bar = Object.assign(element(), { offsetTop: 0, querySelector: selector => selector === ".tab-indicator" ? indicator : active });

  assert.equal(motion.syncIndicator(bar, ".nav-btn.active"), false);
  assert.equal(indicator.hidden, true);
  active = tabs.home;
  assert.equal(motion.syncIndicator(bar, ".nav-btn.active"), true);
  assert.equal(indicator.hidden, false);
  assert.equal(indicator.style.transform, "translate3d(8px, 4px, 0)");
  assert.equal(indicator.style.transition, "");
  assert.ok(bar.classes.has("has-tab-indicator"));
  active = tabs.logs;
  motion.syncIndicator(bar, ".nav-btn.active");
  assert.equal(indicator.style.transform, "translate3d(196px, 4px, 0)");
  assert.equal(indicator.style.width, "92px");
  assert.match(shell, /<nav class="topbar"[^>]*>\s*<span class="tab-indicator" hidden aria-hidden="true"><\/span>/);
});

test("the update row keeps the update check, download and reboot buttons side by side", () => {
  const row = (from) => {
    const start = shell.lastIndexOf('<div class="nordic-update-actions">', shell.indexOf(`id="${from}"`));
    return shell.slice(start, shell.indexOf("</div>", start));
  };
  const ids = html => [...html.matchAll(/<button id="([A-Za-z]+)"/g)].map(match => match[1]);
  assert.deepEqual(ids(row("nordicDeviceUpdate")), ["nordicDeviceUpdate", "btnGitPull", "btnGitForceSync", "btnUpdateReboot"]);
  assert.match(row("nordicDeviceUpdate"), /<button id="btnGitForceSync" hidden /);
  assert.deepEqual(ids(row("nordicCheckUpdate")), ["nordicCheckUpdate", "nordicHomeReboot"]);
  assert.match(row("nordicDeviceUpdate"), /<button id="btnUpdateReboot" hidden class="btn nordic-apply" type="button" data-nordic-text="nordic_reboot_apply">/);

  assert.match(css, /\.nordic-update-actions \{ display: flex; min-width: 0; gap: 8px; \}/);
  assert.match(css, /\.nordic-update-actions > \.btn \{ flex: 1 1 0; min-width: 0; min-height: 44px;/);
  assert.match(css, /\.nordic-update-actions > \[hidden\] \{ display: none; \}/);

  // Applying asks for the same confirmation as any reboot.
  const tools = read("src/features/tools/runtime.js");
  assert.match(tools, /bindOnce\("btnUpdateReboot", async/);
  assert.match(tools, /activationTarget\(current\) !== target/);
  assert.match(tools, /bindOnce\("btnReboot", async/);
  assert.match(tools, /if \(await allowGeneralRestart\(\)\) await runTool\("reboot"\)/);
  for (const language of ["ko", "en", "zh"]) {
    const strings = read(`js/translations/${language}.js`);
    for (const key of ["nordic_reboot_apply", "nordic_reboot", "nordic_check_update", "nordic_update_ready", "confirm_reboot"]) {
      assert.match(strings, new RegExp(`\\b${key}: "[^"]+"`), `${language}.${key}`);
    }
  }
});

test("following gap levels 1 to 4 are listed back to back and related settings stay together", () => {
  const leaves = menu.flatMap(category => category.groups)
    .flatMap(group => group.groups || [group]).map(leaf => leaf.params);
  const gap = leaves.find(params => params.includes("LeadDecelGap1"));
  const start = gap.indexOf("LeadDecelGap1");
  assert.deepEqual(gap.slice(start - 1, start + 4),
    ["CruiseGapLevels", "LeadDecelGap1", "LeadDecelGap2", "LeadDecelGap3", "LeadDecelGap4"]);
  const response = gap.indexOf("LeadAccelResponse");
  assert.deepEqual(gap.slice(response, response + 5),
    ["LeadAccelResponse", ...[1, 2, 3, 4].map(level => `LeadAccelResponseTF${level}`)]);

  // Every labelled run of related settings is one unbroken stretch of its menu
  // leaf, in the listed order, and no setting belongs to two runs.
  const seen = new Set();
  for (const [labels, names] of nordicSubgroups) {
    assert.equal(labels.filter(Boolean).length, 3, names[0]);
    const leaf = leaves.find(params => params.includes(names[0]));
    assert.deepEqual(leaf.slice(leaf.indexOf(names[0]), leaf.indexOf(names[0]) + names.length), names, labels[0]);
    for (const name of names) {
      assert.equal(seen.has(name), false, name);
      seen.add(name);
    }
  }
  assert.equal(subgroupLabel("LeadDecelGap3", "ko"), "차간 단계별 거리");
  assert.equal(subgroupLabel("LeadDecelGap3", "en"), "Following gap by level");
  assert.equal(subgroupLabel("LeadDecelGap3", "zh"), "各档车距");
  assert.equal(subgroupLabel("RecordRoadCam", "ko"), "");
});

test("the home vehicle is drawn from theme tokens defined for both dark and light", () => {
  const start = shell.indexOf('<svg class="nordic-sedan"');
  const svg = shell.slice(start, shell.indexOf("</svg>", start));
  assert.doesNotMatch(svg, /(?:fill|stroke)="(?!url\(#)/);
  assert.doesNotMatch(svg, /style=|#[0-9a-fA-F]{6}\b/);
  for (const layer of ["body", "glass", "trim", "chrome", "outline", "lamp", "tail", "glow", "shadow", "egpu"]) {
    assert.match(svg, new RegExp(`class="nordic-car-${layer}"`), layer);
  }
  const car = css.slice(css.indexOf(".nordic-sedan {"), css.indexOf(".nordic-home-grid {"));
  assert.doesNotMatch(car, /#[0-9a-fA-F]{3,8}\b/);
  const light = read("css/pages/nordic-theme.css");
  const tokens = [...new Set(car.match(/--nordic-car-[a-z-]+/g))];
  assert.ok(tokens.length >= 18);
  for (const token of tokens) {
    assert.match(css, new RegExp(`\\n  ${token}: `), `dark ${token}`);
    assert.match(light, new RegExp(`\\n  ${token}: `), `light ${token}`);
  }
  assert.match(car, /\.nordic-hero\[data-drive="onroad"\] \.nordic-car-glow \{ opacity: \.75; \}/);
  assert.match(car, /\.nordic-hero\[data-egpu="active"\] \.nordic-car-egpu \{ opacity: 1; \}/);
});
