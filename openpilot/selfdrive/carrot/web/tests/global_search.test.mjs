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
  return {
    hidden: false, children: [], value: "", dataset: {},
    classList: { add() {}, remove() {} },
    addEventListener(type, handler) { events.set(type, handler); },
    dispatch(type) { return events.get(type)?.({ preventDefault() {} }); },
    show() {}, close() {}, setAttribute() {}, focus() {}, scrollIntoView() {},
    append(...children) { this.children.push(...children); },
    replaceChildren() { this.children = []; },
    get childElementCount() { return this.children.length; },
    querySelector() { return this.children[0]; },
    click() { return this.onclick?.(); },
  };
}

function fixture(t) {
  const nodes = new Map();
  const background = node();
  const document = {
    getElementById(id) {
      if (!nodes.has(id)) nodes.set(id, node());
      return nodes.get(id);
    },
    querySelectorAll: () => [background],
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
    results: document.getElementById("hybridSearchResults"), open: document.getElementById("hybridSearchOpen"),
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
