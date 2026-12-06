import assert from "node:assert/strict";
import { readFileSync } from "node:fs";
import test from "node:test";
import vm from "node:vm";
import { canSubmitSearch, createGlobalSearch } from "../src/features/search/global.js";

test("search ignores Enter during Hangul composition and the legacy IME key event", () => {
  for (const [composing, event] of [
    [true, {}],
    [false, { isComposing: true }],
    [false, { keyCode: 229 }],
  ]) {
    assert.equal(canSubmitSearch(composing, event), false);
  }
  assert.equal(canSubmitSearch(false, { key: "Enter" }), true);
});

const nordicSource = readFileSync(new URL("../src/entries/nordic.js", import.meta.url), "utf8");
const selectionSource = nordicSource.slice(nordicSource.indexOf("  async select(target)"), nordicSource.lastIndexOf("});"));

function node() {
  const events = new Map();
  const attributes = new Map();
  return {
    hidden: false, children: [], value: "", dataset: {},
    classList: { add() {}, remove() {} },
    addEventListener(type, handler) { events.set(type, handler); },
    dispatch(type) { return events.get(type)?.({ preventDefault() {} }); },
    show() {}, close() {},
    setAttribute(name, value) { attributes.set(name, value); },
    getAttribute(name) { return attributes.get(name); },
    focus() {}, scrollIntoView() {},
    append(...children) { this.children.push(...children); },
    replaceChildren() { this.children = []; },
    get childElementCount() { return this.children.length; },
    querySelector() { return this.children[0]; },
    click() { return events.get("click")?.({ currentTarget: this }) ?? this.onclick?.(); },
  };
}

function fixture(t) {
  const nodes = new Map();
  const background = node();
  const triggers = Array.from({ length: 7 }, node);
  const document = {
    getElementById(id) {
      if (!nodes.has(id)) nodes.set(id, node());
      return nodes.get(id);
    },
    querySelectorAll: selector => selector === ".nordic-search-trigger" ? triggers : [background],
    createElement: node,
    body: node(),
  };
  const panel = document.getElementById("hybridSearchPanel");
  panel.hidden = true;
  const stack = [{ page: "home" }];
  let index = 0;
  const history = {
    get state() { return stack[index]; },
    replaceState(state) { stack[index] = state; },
    pushState(state) { stack.splice(++index, stack.length, state); },
    back() { index -= 1; },
    forward() { index += 1; },
  };
  const original = { document: globalThis.document, history: globalThis.history };
  Object.assign(globalThis, { document, history });
  t.after(() => {
    for (const [key, value] of Object.entries(original)) {
      if (value === undefined) delete globalThis[key];
      else globalThis[key] = value;
    }
  });
  const writes = [];
  const destinations = [];
  const write = (...args) => writes.push(args);
  const route = { route: "drive-a", date: "2026-12-05", title: "삭제 확인용 주행", entry: {} };
  const { select } = vm.runInNewContext(`({${selectionSource}})`, {
    document, history, showPage: page => destinations.push(page),
    openNordicSetting: id => { destinations.push(id); history.replaceState({ page: "setting" }); },
    window: { CarrotLogsRuntime: { activateTab() {}, dashcam: { openDetail: id => destinations.push(id) } } },
    fetch: write, postJson: write, requestJson: write, writeParam: write, runTool: write,
  });
  const search = createGlobalSearch({
    text: key => key, select,
    settings: async () => [{ name: "Switch", title: "스위치", haystack: "스위치", source: "carrot" }],
    records: async () => ({ routes: [route], nextOffset: 1, hasMore: false }),
    device: async () => [{ id: "btnReboot", title: "재부팅" }],
    values: async () => ({ Switch: "On" }),
  });
  return { search, panel, background, history, destinations, writes,
    input: document.getElementById("hybridSearchInput"), form: document.getElementById("hybridSearchForm"),
    results: document.getElementById("hybridSearchResults"), triggers, open: triggers[0],
    close: document.getElementById("hybridSearchClose") };
}

for (const [query, expected] of [
  ["재부팅", ["tools"]], ["삭제", ["logs", "drive-a"]], ["스위치", ["Switch"]],
]) {
  test(`Enter on ${query} selects its destination without any writes`, async t => {
    const f = fixture(t);
    f.input.value = query;
    f.open.click();
    await new Promise(setImmediate);
    assert.equal(f.results.childElementCount, 1);
    f.form.dispatch("submit");
    await new Promise(setImmediate);
    assert.equal(f.panel.hidden, true);
    assert.deepEqual(f.destinations, expected);
    assert.deepEqual(f.writes, []);
    assert.equal(f.history.state.globalSearch, undefined);
  });
}

test("Back closes search and Forward strips the overlay state without reopening it", t => {
  const f = fixture(t);
  f.open.click();
  assert.equal(f.panel.hidden, false);
  assert.equal(f.background.inert, true);
  f.close.click();
  assert.equal(f.search.onPop(f.history.state), true);
  assert.equal(f.panel.hidden, true);
  assert.equal(f.background.inert, false);
  f.history.forward();
  assert.equal(f.history.state.globalSearch, true);
  assert.equal(f.search.onPop(f.history.state), false);
  assert.equal(f.history.state.globalSearch, undefined);
  assert.equal(f.panel.hidden, true);
  assert.deepEqual(f.writes, []);
});

test("each page header uses the shared search dialog and resets its own expanded state", t => {
  const f = fixture(t);
  for (const trigger of f.triggers) {
    trigger.click();
    assert.equal(f.panel.hidden, false);
    assert.deepEqual(f.triggers.filter(button => button.getAttribute("aria-expanded") === "true"), [trigger]);
    f.close.click();
    assert.equal(f.search.onPop(f.history.state), true);
    assert.equal(f.panel.hidden, true);
    assert.equal(trigger.getAttribute("aria-expanded"), "false");
  }
});

test("search is placed in page headers and desktop navigation without a standalone row", () => {
  const html = readFileSync(new URL("../index.html", import.meta.url), "utf8");
  const css = readFileSync(new URL("../css/pages/nordic.css", import.meta.url), "utf8");
  assert.doesNotMatch(html + css, /hybrid-searchbar/);
  const triggers = html.match(/<button[^>]+class="btn nordic-search-trigger"[^>]*>/g);
  assert.equal(triggers.length, 7);
  assert.equal(triggers.filter(button => button.includes('aria-controls="hybridSearchPanel"')).length, 7);
  for (const title of ["nordicHomeTitle", "v2-title", "nordicSettingsBack", "itemsTitle", "toolsTitle", "nordic_logs"]) {
    assert.match(html, new RegExp(`nordic-page-header[^\n]*>[\\s\\S]{0,240}${title}[\\s\\S]{0,210}nordic-search-trigger`));
  }
  assert.match(html, /<nav class="topbar"[\s\S]*?nordic-search-trigger[^<]*<\/button>\s*<\/nav>/);
});
