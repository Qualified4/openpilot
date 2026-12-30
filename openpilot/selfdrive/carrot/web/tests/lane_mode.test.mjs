import assert from "node:assert/strict";
import test from "node:test";

import { createRoadOverlayPolicy } from "../src/features/drive/contents/vision/road_overlay_policy.js";


test("road overlay selects matching geometry and style without mixing user intent", () => {
  const policy = createRoadOverlayPolicy();
  const modelPath = { x: [0, 10, 20], y: [0, 0, 0] };
  const lanePath = { x: [0, 10, 20], y: [0, 0.1, 0.2] };
  const overlayState = {
    modelV2: { position: modelPath },
    lateralPlan: { position: lanePath, useLaneLines: false },
    carControl: { longActive: true },
  };
  const params = {
    ShowPathMode: 1,
    ShowPathColor: 11,
  };

  overlayState.lateralPlan.useLaneLines = true;
  const result = policy.resolve(overlayState, { controlsState: { activeLaneLine: true } }, params);
  assert.equal(result.selectedPath.pathSource, "modelV2");
  assert.equal(result.selectedPath.pathData, modelPath);
  assert.equal(result.pathStyle.mode, 1);
});
