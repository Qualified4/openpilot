import assert from "node:assert/strict";
import { readFileSync } from "node:fs";
import test from "node:test";
import { runInNewContext } from "node:vm";

const script = readFileSync(new URL("../js/shared/theme.js", import.meta.url), "utf8");

test("browser theme follows the system until explicitly fixed and recovers from invalid stored modes", () => {
  const window = new EventTarget();
  const system = Object.assign(new EventTarget(), { matches: false });
  const dataset = {};
  const schemes = [{}, {}];
  const colors = [{ media: "(prefers-color-scheme: dark)" }, { media: "(prefers-color-scheme: light)" }];
  const modes = { auto: {}, light: {}, dark: {} };
  const choice = selector => modes[selector.match(/value="(\w+)"/)[1]];
  let stored = "old-mode";
  runInNewContext(script, {
    matchMedia: () => system, Event, window,
    document: {
      documentElement: { dataset },
      querySelectorAll: selector => selector.includes("theme-color") ? colors : schemes,
      querySelector: choice,
    },
    localStorage: { getItem: () => stored, setItem: (_, mode) => { stored = mode; } },
  });
  const verify = (mode, active, scheme, bars) => {
    assert.deepEqual(dataset, { themeMode: mode, theme: active });
    assert.equal(modes[mode].checked, true);
    assert.deepEqual(schemes.map(meta => meta.content), [scheme, scheme]);
    assert.deepEqual(colors.map(meta => meta.content), bars);
  };
  const dark = "#141413", light = "#F1EFE9";
  verify("auto", "dark", "dark light", [dark, light]);
  window.setNordicThemeMode("light");
  verify("light", "light", "only light", [light, light]);
  assert.equal(stored, "light");
  window.setNordicThemeMode("dark");
  system.matches = true;
  system.dispatchEvent(new Event("change"));
  verify("dark", "dark", "dark", [dark, dark]);
  window.setNordicThemeMode("auto");
  verify("auto", "light", "dark light", [dark, light]);
  system.matches = false;
  system.dispatchEvent(new Event("change"));
  verify("auto", "dark", "dark light", [dark, light]);
});
