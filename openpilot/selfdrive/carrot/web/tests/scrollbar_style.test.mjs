import assert from "node:assert/strict";
import { readdirSync, readFileSync } from "node:fs";
import test from "node:test";

const root = new URL("../", import.meta.url);
const sheets = ["css/", "src/"].flatMap(dir => readdirSync(new URL(dir, root), { recursive: true })
  .filter(name => name.endsWith(".css") && !/generated|vendor/.test(name)).map(name => dir + name));

/* Chrome ignores ::-webkit-scrollbar styling on elements with either property. */
test("only the fallback for other browsers sets the standard scrollbar properties", () => {
  for (const name of sheets) {
    const css = readFileSync(new URL(name, root), "utf8").replace(/@supports not selector\(::-webkit-scrollbar\) \{[^}]*\}\s*\}/, "");
    assert.doesNotMatch(css, /scrollbar-width:\s*thin|scrollbar-color:/, name);
  }
});
