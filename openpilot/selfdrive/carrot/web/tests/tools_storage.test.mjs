import assert from "node:assert/strict";
import test from "node:test";

import { buildToolsDeviceInfoDialog } from "../src/features/tools/device_info.js";
import { formatStorage, loadStorage, storageModel } from "../src/features/tools/storage.js";

const GiB = 2 ** 30;
const usage = {
  ok: true, total: 100 * GiB, free: 20 * GiB, age_seconds: 3, driving: false,
  sizes: { software: 10 * GiB, carrot: GiB, logs: 15 * GiB, video: 40 * GiB, screen: 4 * GiB },
};

test("every used byte is in exactly one part and the rest is other", () => {
  const model = storageModel(usage);
  assert.deepEqual(model.parts.map(({ key, bytes }) => [key, bytes / GiB]),
    [["software", 10], ["carrot", 1], ["logs", 15], ["video", 40], ["screen", 4], ["other", 10]]);
  const crowded = storageModel({ ...usage, sizes: { ...usage.sizes, video: 90 * GiB } });
  assert.equal(crowded.parts.reduce((sum, part) => sum + part.bytes, 0), 80 * GiB);
});

test("totals alone are usable during a drive and broken totals are not", () => {
  const model = storageModel({ ...usage, sizes: null, age_seconds: null, driving: true });
  assert.equal(model.parts, null);
  assert.equal(model.free, usage.free);
  for (const broken of [undefined, {}, { ...usage, total: 0 }, { ...usage, free: 101 * GiB }]) {
    assert.equal(storageModel(broken), null);
  }
});

test("both units are exact and a sliver is not shown as nothing", () => {
  assert.equal(formatStorage(100 * GiB, "GiB"), "100.0 GiB");
  assert.equal(formatStorage(100 * GiB, "GB"), "107.4 GB");
  assert.equal(formatStorage(5000, "GB"), "<0.1 GB");
  assert.equal(formatStorage(0, "GB"), "0.0 GB");
});

test("the dialog opens with a storage section that goes away when it cannot be read", async () => {
  assert.match(buildToolsDeviceInfoDialog({}).html, /data-tools-storage/);
  let removed = 0;
  const section = { isConnected: true, remove() { removed += 1; } };
  const root = { querySelector: () => section };
  await loadStorage(root, async () => { throw new Error("404"); });
  assert.equal(removed, 1);
  section.isConnected = false;
  await loadStorage(root, async () => usage);
  assert.equal(removed, 1, "a closed dialog is left alone");
});
