import assert from "node:assert/strict";
import test from "node:test";

import {
  dashcamUploadArtifactKind,
  dashcamUploadEta,
  dashcamUploadRecovery,
  dashcamUploadSpeed,
  dashcamUploadStats,
} from "../src/features/logs/upload_summary.js";

test("upload artifacts are classified from server kind or original filename", () => {
  assert.equal(dashcamUploadArtifactKind({ kind: "qcamera", name: "anything" }), "qcamera");
  assert.equal(dashcamUploadArtifactKind({ name: "qcamera.ts" }), "qcamera");
  assert.equal(dashcamUploadArtifactKind({ name: "rlog.zst" }), "rlog");
  assert.equal(dashcamUploadArtifactKind({ name: "qlog.zst" }), "");
});

test("upload stats preserve original segment names and count selected artifacts", () => {
  const stats = dashcamUploadStats([
    {
      segment: "00001da7--8626316d57--0",
      files: [
        { kind: "qcamera", name: "qcamera.ts", size: 100 },
        { kind: "rlog", name: "rlog.zst", size: 40 },
      ],
      totalSize: 140,
    },
    {
      segment: "00001da7--8626316d57--1",
      files: [
        { name: "qcamera.mp4", size: 80 },
        { name: "rlog.bz2", size: 20 },
      ],
      totalSize: 100,
    },
  ]);

  assert.deepEqual(stats.segmentNames, [
    "00001da7--8626316d57--0",
    "00001da7--8626316d57--1",
  ]);
  assert.equal(stats.segments, 2);
  assert.equal(stats.qcamera, 2);
  assert.equal(stats.rlog, 2);
  assert.equal(stats.files, 4);
  assert.equal(stats.bytes, 240);
});

const KIB = 1024;
const MIB = 1024 * 1024;

function uploading(extra = {}) {
  return {
    bytes_total: 100 * MIB,
    bytes_current: 100 * MIB - Math.round(69.2 * MIB),
    bytes_per_second: 900 * KIB,
    window_bytes_per_second: Math.round(57.7 * KIB),
    average_bytes_per_second: 354 * KIB,
    ...extra,
  };
}

test("upload ETA uses the displayed window speed, not the whole-job average", () => {
  const snapshot = uploading();
  assert.equal(dashcamUploadSpeed(snapshot), Math.round(57.7 * KIB));
  // 69.2 MiB at 57.7 KiB/s is about 1228 s: 20 min 30 s after 10 s rounding.
  assert.deepEqual(dashcamUploadEta(snapshot), { hours: 0, minutes: 20, seconds: 30 });
});

test("upload ETA is hidden until the server reports a whole-job average", () => {
  const snapshot = uploading();
  delete snapshot.average_bytes_per_second;
  assert.equal(dashcamUploadEta(snapshot), null);
});

test("a stalled window hides the ETA", () => {
  assert.equal(dashcamUploadEta(uploading({ window_bytes_per_second: 0 })), null);
});

test("an active PUT retry replaces the ETA with the recovery state", () => {
  const snapshot = uploading({ upload_retry: { active: true, attempt: 2, reason: "timeout", backoff_ms: 1000 } });
  assert.deepEqual(dashcamUploadRecovery(snapshot), { attempt: 2, reason: "timeout" });
  assert.equal(dashcamUploadEta(snapshot), null);
});

test("snapshots without an active retry keep the ETA (older servers)", () => {
  assert.equal(dashcamUploadRecovery(uploading()), null);
  assert.equal(dashcamUploadRecovery(uploading({ upload_retry: { active: false, attempt: 3 } })), null);
  assert.notEqual(dashcamUploadEta(uploading({ upload_retry: { active: false } })), null);
});
