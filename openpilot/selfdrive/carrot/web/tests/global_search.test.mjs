import assert from "node:assert/strict";
import test from "node:test";
import { canSubmitSearch } from "../src/features/search/global.js";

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
