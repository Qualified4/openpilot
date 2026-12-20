import assert from "node:assert/strict";
import { readFileSync } from "node:fs";
import test from "node:test";
import vm from "node:vm";

const source = readFileSync(new URL("../js/shared/ui/tab_motion.js", import.meta.url), "utf8");
const context = vm.createContext({});
vm.runInContext(source, context);
const { scrollState } = context.CarrotTabMotion;

test("accumulates small movements from the last extreme and shows at both edges", () => {
  let state;
  for (const [position, hidden] of [[0,false],[16,false],[27,false],[28,true],[60,true],[55,true],[54,false],[65,false],[66,true],[176,false]]) {
    state = scrollState(state, position, 200);
    assert.equal(state.hidden, hidden, String(position));
  }
  for (let y = 0; y <= 32; y++) {
    state = scrollState(state, y, 200);
    assert.equal(state.hidden, y >= 28);
  }
});

test("fractional reversal, overscroll, pauses and short content", () => {
  let state = scrollState(undefined, -15, 200);
  for (const y of [32, 32, 32.5, 26.6, 27, 26.6]) {
    state = scrollState(state, y, 200);
    assert.equal(state.hidden, true);
  }
  assert.equal(scrollState(state, 26.5, 200).hidden, false);
  assert.equal(scrollState(state, 300, 200).anchor, 200);
  for (const max of [0, 52, 53]) assert.equal(scrollState(undefined, 28, max).hidden, max === 53);
});

test("switching columns uses the new owner's previous position, restoration resets the anchor", () => {
  const hidden = scrollState(undefined, 32, 200);
  assert.equal(scrollState({ ...hidden, anchor: 120 }, 114, 200).hidden, false);
  assert.equal(scrollState(hidden, 32, 50).hidden, false);
  assert.equal(scrollState({ anchor: 120, hidden: false }, 131, 200).hidden, false);
});
