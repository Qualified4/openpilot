import assert from "node:assert/strict";
import { readFileSync } from "node:fs";
import test from "node:test";

const load = path => readFileSync(new URL(path, import.meta.url), "utf8");
const nordic = load("../css/pages/nordic.css");
const tools = load("../src/features/tools/styles/main.css");

test("notification header actions share a centered 44px target", () => {
  const actions = tools.match(/#pageTools \.tools-console-log__headerActions > button \{([^}]+)\}/)[1];
  assert.match(actions, /place-items: center/);
  assert.match(actions, /height: 44px/);
  assert.match(actions, /min-width: 44px/);
  assert.doesNotMatch(nordic, /#btnCloseToolsNotifications\s*\{[^}]*margin-bottom/);
});

test("the mobile page budget reserves the same safe-area-aware height as the bottom tabs", () => {
  assert.match(nordic, /:root \{[^}]*--nordic-nav-height: calc\(52px \+ env\(safe-area-inset-bottom/);
  assert.match(nordic, /--page-shell-height: calc\(var\(--app-vv-height, 100dvh\) - var\(--nordic-nav-height\) - env\(safe-area-inset-top, 0px\)\)/);
  assert.match(nordic, /#pageTools \{\s*--tools-page-height: var\(--page-shell-height\)/);
  assert.match(tools, /#toolsNotificationsBackdrop:not\(\[hidden\]\):has\(\+ \.tools-notifications--portrait\) \{[^}]*inset: var\(--tools-notifications-top\) 0 var\(--nordic-nav-height\)/);
});
