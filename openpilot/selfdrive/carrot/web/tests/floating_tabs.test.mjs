import assert from "node:assert/strict";
import { readFileSync } from "node:fs";
import test from "node:test";
import vm from "node:vm";

const source = readFileSync(new URL("../js/shared/ui/tab_motion.js", import.meta.url), "utf8");
const context = vm.createContext({});
vm.runInContext(source, context);

test("the pill hides for dialogs and the keyboard only, never for scrolling", () => {
  assert.equal(context.CarrotTabMotion.scrollState, undefined);
  assert.doesNotMatch(source, /addEventListener\("(?:scroll|wheel|touchmove)"/);
});

test("the floating pill keeps a tap strip over its side, bottom and safe-area gaps", () => {
  // Browser proof: floating_tabs_browser.test.mjs "taps that miss a tab ...".
  const css = readFileSync(new URL("../css/pages/fold.css", import.meta.url), "utf8");
  const pill = css.slice(css.indexOf("inset: auto 16px calc(12px + env(safe-area-inset-bottom, 0px));"));
  const strip = pill.match(/&::after \{([^}]*)\}/)?.[1] ?? "";
  assert.match(pill.slice(0, pill.indexOf("&::after")), /overflow: visible;/);
  assert.match(strip, /left: calc\(\(100% - 100vw\) \/ 2\);/);
  assert.match(strip, /right: calc\(\(100% - 100vw\) \/ 2\);/);
  assert.match(strip, /bottom: calc\(-13px - env\(safe-area-inset-bottom, 0px\)\);/);
});
