import assert from "node:assert/strict";
import { readFileSync } from "node:fs";
import test from "node:test";
import vm from "node:vm";
import { createSettingsGroupRenderPlan } from "../src/features/settings/dom_renderer.js";
import { SETTING_DERIVED_IDS } from "../src/features/settings/derived_model.js";

const root = new URL("../", import.meta.url);
const source = readFileSync(new URL("js/shared/ui/navigation.js", root), "utf8");
const settings = readFileSync(new URL("js/pages/setting.js", root), "utf8");
const favoriteGroup = SETTING_DERIVED_IDS.favoritesGroup;

function functionSource(text, name) {
  const start = text.search(new RegExp(`^(?:async )?function ${name}\\(`, "m"));
  assert.notEqual(start, -1);
  const end = text.indexOf("\n}", start);
  return text.slice(start, end + 2);
}

function createView({ split = false, detail = null, group = "Cruise", previousPage = "tools", inlineSearch = false } = {}) {
  const calls = [];
  const favoriteButton = { active: group === favoriteGroup };
  const history = {
    state: { page: "setting", screen: detail ? "detail" : "items", group },
    back() { calls.push(["browserBack", previousPage]); },
    replaceState(state) { this.state = state; },
    pushState(state) { this.state = state; },
  };
  const context = vm.createContext({
    CURRENT_PAGE: "setting", CURRENT_GROUP: group, CURRENT_SETTING_DETAIL: detail,
    SETTING_INLINE_SEARCH_GROUP: "search", itemsTitle: {}, history,
    window: { scrollTo() {} }, requestAnimationFrame: (fn) => fn(),
    shouldUseSettingSplitLayout: () => split, isSettingSplitMode: () => split,
    isCarrotSettingTabActive: () => true,
    closeSettingSearchPanel: (options) => calls.push(["closeSearch", options.syncHistory]),
    syncSettingViewportLayout: async () => calls.push(["splitRoot"]),
    showSettingScreen: (screen, push) => calls.push(["screen", screen, push]),
    setSettingItemsScrollTop: () => {},
    transitionSettingItemsContent: async (render, direction) => {
      calls.push(["transition", direction]);
      await render();
    },
    settingValueRepository: { invalidateGroup: (name) => calls.push(["invalidate", name]) },
    hasRenderedSettingItems: () => false,
    renderGroups: () => {
      const plan = createSettingsGroupRenderPlan({
        groups: [{ group: favoriteGroup }, { group: "Cruise" }],
        currentGroup: context.CURRENT_GROUP,
        ids: SETTING_DERIVED_IDS,
      });
      favoriteButton.active = plan.entries[0].active;
    },
    isSettingFavoritesGroup: (name) => name === favoriteGroup,
    getSettingDetailEntry: () => null,
    expandNordicAdvanced: () => {},
    saveCurrentSettingScrollPosition: () => {},
    syncSettingGroupChrome: () => {
      if (group === "search") history.state.inlineSearchQuery = "StoppingAccel";
    },
    renderItems: async (name, options) => calls.push(["render", name, options.scrollMode]),
    ...(inlineSearch ? {
      showSettingInlineSearchResultsInGroups: async () => calls.push(["inlineSearchSurface"]),
    } : {}),
  });
  vm.runInContext([
    functionSource(source, "goToSettingParent"),
    functionSource(source, "resetSettingPageToRoot"),
    functionSource(settings, "activateSettingGroup"),
    functionSource(settings, "selectSettingDetail"),
    source.match(/^if \(itemsTitle\) itemsTitle\.onclick = .*;$/m)[0],
  ].join("\n"), context);
  return { context, calls, history, favoriteButton, click: () => context.itemsTitle.onclick() };
}

for (const previousPage of ["tools", "carrot", "terminal"]) {
  test(`group header returns to settings root even when browser history points to ${previousPage}`, async () => {
    const view = createView({ previousPage });
    await view.click();
    assert.ok(view.calls.some((call) => call[0] === "screen" && call[1] === "groups"));
    assert.equal(view.history.state.page, "setting");
    assert.equal(view.history.state.screen, "groups");
    assert.equal(view.calls.some((call) => call[0] === "browserBack"), false);
  });
}

for (const split of [false, true]) {
  test(`detail header restores its group and scroll position (split=${split})`, async () => {
    const view = createView({ split, detail: "StoppingAccel" });
    await view.click();
    assert.equal(view.context.CURRENT_SETTING_DETAIL, null);
    assert.equal(view.history.state.screen, "items");
    assert.equal(view.history.state.group, "Cruise");
    assert.ok(view.calls.some((call) => call.join() === "render,Cruise,restore"));
    assert.ok(view.calls.some((call) => call.join() === "transition,backward"));
    assert.equal(view.calls.some((call) => call[0] === "browserBack"), false);
  });
}

test("split group header closes the items pane and returns to the settings root", async () => {
  const view = createView({ split: true });
  await view.click();
  assert.ok(view.calls.some((call) => call[0] === "screen" && call[1] === "groups"));
  assert.deepEqual({ ...view.history.state }, { page: "setting", screen: "groups", group: null });
  assert.equal(view.calls.some((call) => call[0] === "browserBack"), false);
});

for (const split of [false, true]) {
  test(`favorites back clears the selection and allows reopening (split=${split})`, async () => {
    const view = createView({ split, group: favoriteGroup });
    assert.equal(view.favoriteButton.active, true);
    await view.click();
    assert.equal(view.context.CURRENT_GROUP, null);
    assert.equal(view.context.CURRENT_SETTING_DETAIL, null);
    assert.equal(view.favoriteButton.active, false);
    assert.deepEqual({ ...view.history.state }, { page: "setting", screen: "groups", group: null });
    assert.equal(view.calls.some(([call]) => call === "splitRoot" || call === "browserBack"), false);
    await view.context.activateSettingGroup(favoriteGroup);
    assert.ok(view.calls.some(([call, group]) => call === "render" && group === favoriteGroup));
    assert.equal(view.favoriteButton.active, true);
  });
}

test("a direct settings list detail clears the favorites highlight and returns to the list", async () => {
  const view = createView({ split: true, group: favoriteGroup });
  await view.context.selectSettingDetail("Cruise", "StoppingAccel", true, { nordicList: true });
  assert.equal(view.favoriteButton.active, false);
  assert.equal(view.history.state.nordicList, true);
  await view.click();
  assert.equal(view.context.CURRENT_GROUP, null);
  assert.equal(view.history.state.screen, "groups");
});

test("successive taps in the settings screens bypass the double-tap zoom guard", () => {
  const listeners = new Map();
  class Element {
    constructor(inSettings) { this.inSettings = inSettings; }
    closest(selector) { return this.inSettings && selector === "#settingScreenHost" ? this : null; }
  }
  const context = vm.createContext({
    Element,
    document: { addEventListener: (name, listener) => listeners.set(name, listener) },
  });
  vm.runInContext(functionSource(source, "disableViewportZoomGestures"), context);
  context.disableViewportZoomGestures();
  const tap = (inSettings) => {
    let prevented = false;
    listeners.get("touchend")({
      target: new Element(inSettings), cancelable: true, preventDefault: () => { prevented = true; },
    });
    return prevented;
  };
  assert.equal(tap(false), false);
  assert.equal(tap(true), false);
  assert.equal(tap(true), false);
  assert.equal(tap(false), true);
});

test("search detail returns to results with its query, then to the settings root", async () => {
  const view = createView({ group: "search", detail: "StoppingAccel" });
  await view.click();
  assert.ok(view.calls.some((call) => call.join() === "invalidate,search"));
  assert.equal(view.history.state.inlineSearchQuery, "StoppingAccel");
  await view.click();
  assert.equal(view.history.state.screen, "groups");
  assert.equal(view.calls.some((call) => call[0] === "browserBack"), false);
});

test("single-column search detail header returns to the in-place results", async () => {
  const view = createView({ group: "search", detail: "StoppingAccel", inlineSearch: true });
  await view.click();
  assert.ok(view.calls.some((call) => call.join() === "inlineSearchSurface"));
  assert.equal(view.calls.some((call) => call[0] === "transition"), false);
  assert.equal(view.calls.some((call) => call[0] === "render"), false);
  assert.equal(view.history.state.screen, "detail");
  assert.equal(view.history.state.group, "search");
});

test("split layout keeps the items flow for a search detail header", async () => {
  const view = createView({ split: true, group: "search", detail: "StoppingAccel", inlineSearch: true });
  await view.click();
  assert.equal(view.calls.some((call) => call.join() === "inlineSearchSurface"), false);
  assert.ok(view.calls.some((call) => call.join() === "transition,backward"));
});


test("ATC add-on lives in the original mode selector's details", async () => {
  const { createSettingsDerivedModel } = await import("../src/features/settings/derived_model.js");
  const catalog = JSON.parse(readFileSync(new URL("../../carrot_settings.json", root), "utf8"));
  const parent = catalog.params.find((item) => item.name === "AutoTurnControl");
  const child = catalog.params.find((item) => item.name === "AutoTurnControlRightLaneChange");
  const model = createSettingsDerivedModel({
    catalog: { groups: [], categories: [], items_by_group: { ATC: [parent, child] } },
    language: "ko", favorites: [], profiles: [],
  });
  assert.equal(parent.max, 3);
  assert.equal(child.default, 0);
  assert.equal(child.control, "slider");
  assert.equal(child.min, 0);
  assert.equal(child.max, 500);
  assert.equal(child.unit, 50);
  assert.deepEqual(model.getItemEntriesForGroup("ATC").map((e) => e.item.name), [parent.name]);
  assert.deepEqual(model.getDetailEntries("ATC", parent.name).map((e) => e.item.name), [parent.name, child.name]);
});


test("live geometry is one directly adjustable setting with zero as vehicle default", async () => {
  const { createSettingsDerivedModel } = await import("../src/features/settings/derived_model.js");
  const catalog = JSON.parse(readFileSync(new URL("../../carrot_settings.json", root), "utf8"));
  assert.equal(catalog.params.some((item) => item.name === "CenterToFrontRatioEnabled"), false);
  const ratio = catalog.params.find((item) => item.name === "CenterToFrontRatio");
  const model = createSettingsDerivedModel({
    catalog: { groups: [], categories: [], items_by_group: { STEER: [ratio] } },
    language: "ko", favorites: [], profiles: [],
  });
  assert.equal(ratio.default, 0);
  assert.equal(ratio.display_unit, "percent");
  assert.equal(ratio.detail_parent, undefined);
  assert.deepEqual(model.getItemEntriesForGroup("STEER").map((e) => e.item.name), [ratio.name]);
});

test("geometry numeric entry and step buttons skip the unsupported gap in both directions", () => {
  const context = vm.createContext({});
  vm.runInContext(functionSource(settings, "normalizeSettingNumericValue"), context);
  const normalize = context.normalizeSettingNumericValue;
  const p = { min: 0, max: 69, nonzero_min: 31 };
  assert.equal(normalize(1, p, 0), 31);
  assert.equal(normalize(30, p, 31), 0);
  assert.equal(normalize(30, p), 31);
  assert.equal(normalize(0, p), 0);
  assert.equal(normalize(60, p), 60);
  assert.equal(normalize(100, p), 69);
  assert.equal(normalize(-10, p), 0);
  assert.equal(normalize("bad", p), null);
  assert.equal(normalize("", p), null);
  assert.equal(normalize(1, { min: 0, max: 300 }), 1);
});

test("geometry zero label shows vehicle default without a misleading percent suffix", () => {
  const context = vm.createContext({ LANG: "ko", getDeclaredSettingOptionLabel: () => null, getSettingDisplayUnit: () => "%" });
  vm.runInContext(functionSource(settings, "formatSettingDisplayValue"), context);
  const p = { name: "CenterToFrontRatio", zero_label: { ko: "0 · 차량 기본", en: "0 · Vehicle default" } };
  assert.equal(context.formatSettingDisplayValue(p, 0), "0 · 차량 기본");
  assert.equal(context.formatSettingDisplayValue(p, 60), "60%");
});

test("lead decel gap settings format x100 values as m/s²", () => {
  const context = vm.createContext({
    LANG: "ko",
    getDeclaredSettingOptionLabel: () => null,
    getSettingDisplayType: () => "decelMps2",
    getSettingDisplayUnit: () => "m/s²",
  });
  vm.runInContext(functionSource(settings, "formatSettingDisplayValue"), context);
  const p = { name: "LeadDecelGap1", display_unit: "decelMps2" };
  assert.equal(context.formatSettingDisplayValue(p, 425), "4.25 m/s²");
  assert.equal(context.formatSettingDisplayValue(p, 500), "5.00 m/s²");
  assert.equal(context.formatSettingDisplayValue(p, 650), "6.50 m/s²");
  assert.equal(context.formatSettingDisplayValue(p, 800), "8.00 m/s²");
});

test("the related catalog contains only present, unique controls and preserves individual steering torque", () => {
  const { params } = JSON.parse(readFileSync(new URL("../../carrot_settings.json", root), "utf8"));
  const catalog = new Map(params.map(item => [item.name, item]));
  const linked = params.filter(item => item.related);
  assert.equal(linked.length, 54);
  assert.equal(linked.flatMap(item => item.related).length, 61);
  for (const { name, related } of linked) {
    assert.ok(related.length && new Set(related).size === related.length);
    for (const target of related) assert.ok(target !== name && catalog.has(target), target);
  }
  const torque = catalog.get("LateralTorqueCustom");
  assert.deepEqual(torque.related, ["LateralTorqueAccelFactor", "LateralTorqueFriction"]);
  for (const target of torque.related) assert.equal(catalog.get(target).detail_parent, undefined);
});

test("related links focus children, open Fold details, and respect hidden and search-only controls", async () => {
  const calls = [];
  const element = () => ({
    children: [],
    get childElementCount() { return this.children.length; },
    appendChild(node) { this.children.push(node); },
  });
  const targets = {
    Child: { group: "Turns", item: { name: "Child", title: "거리", detail_parent: "ATC" } },
    Signal: { group: "Signals", item: { name: "Signal", title: "깜박이" } },
    Hidden: { group: "Hidden", item: { name: "Hidden" } },
    Extra: { group: "Safety", item: { name: "Extra", title: "예외", search_only: true } },
  };
  const context = vm.createContext({
    document: { createElement: element }, getUIText: () => "관련 설정",
    CURRENT_GROUP: "Turns", CURRENT_SETTING_DETAIL: "ATC", SETTING_INLINE_SEARCH_GROUP: "Search",
    findSettingItemByName: name => targets[name], getSettingDetailTitle: item => item.title,
    getSettingDerivedModel: () => ({ getGroupMeta: group => ({ category: group === "Hidden" ? "EXCLUDED" : "GENERAL" }) }),
    pendingSettingFocus: null,
    selectSettingDetail(group, parent, push, options) { calls.push(["detail", group, parent, options.nordicList]); },
    focusSettingItem(name) { calls.push(["focus", name]); return true; },
    revealNordicSetting(group, name) { calls.push(["reveal", group, name]); },
    exitSettingInlineSearchSurface() { calls.push(["exit"]); },
    restoreSettingInlineSearch(name) { calls.push(["restore", name]); },
    applySettingInlineSearch(name) { calls.push(["search", name]); },
  });
  for (const name of ["openRelatedSetting", "appendRelatedSettings"]) {
    vm.runInContext(functionSource(settings, name), context);
  }
  const row = element();
  context.appendRelatedSettings(row, { name: "ATC", related: ["Child", "Unknown", "Hidden", "Signal", "Extra"] });
  const links = row.children[0].children;
  assert.deepEqual(links.map(button => button.textContent), ["거리", "깜박이", "예외"]);
  await links[0].onclick();
  context.CURRENT_SETTING_DETAIL = "Other";
  await links[0].onclick();
  assert.equal(context.pendingSettingFocus.name, "Child");
  context.CURRENT_GROUP = "Search";
  await links[1].onclick();
  context.CURRENT_GROUP = "Signals";
  await links[2].onclick();
  assert.equal(context.pendingSettingFocus, null);
  assert.deepEqual(calls, [
    ["focus", "Child"], ["reveal", "Turns", "ATC"], ["detail", "Turns", "ATC", true],
    ["exit"], ["reveal", "Signals", "Signal"], ["detail", "Signals", "Signal", true],
    ["restore", "Extra"], ["search", "Extra"], ["detail", "Search", "Extra", false],
  ]);
});
