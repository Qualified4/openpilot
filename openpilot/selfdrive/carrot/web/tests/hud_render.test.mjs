import assert from "node:assert/strict";
import { readFileSync } from "node:fs";
import test from "node:test";

import { createSpeedPanel } from "../src/features/drive/contents/vision/hud/widgets/speed_panel.js";
import { createLfaIcon } from "../src/features/drive/contents/vision/hud/widgets/lfa_icon.js";
import { mapPayload } from "../src/features/drive/contents/vision/hud/index.js";
import {
  deriveVehicleHudPayload,
  withVehicleHudFields,
} from "../src/features/drive/contents/vision/hud/data_bridge.js";
import { COLORS } from "../src/features/drive/contents/vision/hud/tokens.js";

const hudStyleSource = readFileSync(
  new URL("../src/features/drive/contents/vision/hud/style.js", import.meta.url),
  "utf8",
);

/* Minimal DOM stub — enough for the SVG/DOM helpers the widgets use.
 * The widgets only touch: create(NS), setAttribute, className, textContent,
 * classList.toggle, style.*, append(Child), toggleAttribute. */
class FakeNode {
  constructor(name) {
    this.nodeName = name;
    this.attrs = Object.create(null);
    this.children = [];
    this._text = "";
    this.className = "";
    this.style = {};
    const classes = new Set();
    this.classList = {
      toggle: (c, force) => {
        const on = force === undefined ? !classes.has(c) : Boolean(force);
        if (on) classes.add(c); else classes.delete(c);
        return on;
      },
      add: (c) => classes.add(c),
      remove: (c) => classes.delete(c),
      contains: (c) => classes.has(c),
    };
  }
  get textContent() { return this._text; }
  set textContent(v) { this._text = v == null ? "" : String(v); }
  setAttribute(k, v) { this.attrs[k] = String(v); }
  getAttribute(k) { return k in this.attrs ? this.attrs[k] : null; }
  hasAttribute(k) { return k in this.attrs; }
  toggleAttribute(k, force) {
    const has = k in this.attrs;
    const on = force === undefined ? !has : Boolean(force);
    if (on) this.attrs[k] = ""; else delete this.attrs[k];
    return on;
  }
  appendChild(c) { if (c) this.children.push(c); return c; }
  append(...cs) { for (const c of cs) if (c) this.children.push(c); }
  getBBox() { return { x: 0, y: 0, width: 10, height: 10 }; }
}

const doc = {
  createElementNS: (_ns, name) => new FakeNode(name),
  createElement: (name) => new FakeNode(name),
};

test("existing speed panel renders owner independently of reduction provider", () => {
  const panel = createSpeedPanel(doc);
  const payload = deriveVehicleHudPayload({ carState: { vCruise: 80 }, carrotMan: {
    naviOwner: "naver_v1", naviLifecycle: "guiding", desiredSpeed: 40,
    desiredSource: "hda", decelProvider: "hda",
  }});
  panel.update(mapPayload({ ...payload, vSetKph: 80 }));
  assert.equal(findByClass(panel.el, "chud-t-navigation").textContent, "NAVER");
  assert.equal(findByClass(panel.el, "chud-t-override-label").textContent, "HDA cam");
});

function findByClass(root, cls) {
  const stack = [root];
  while (stack.length) {
    const node = stack.pop();
    if (!node || typeof node !== "object") continue;
    const classAttr = (node.getAttribute?.("class") || node.className || "").split(/\s+/);
    if (classAttr.includes(cls)) return node;
    if (node.children) stack.push(...node.children);
  }
  return null;
}

const isVisible = (node) => node != null && node.style.display !== "none" && !node.hasAttribute?.("hidden");

/* Mirrors the live/replay glue in js/realtime/vision_raw.js deriveCompactHudPayload:
 * the vehicle-derived fields (evActive/cruiseOverride) are spread
 * onto the flat payload, then normalized by mapPayload. Both live and replay feed
 * the identical cereal-state shape, so one fixture exercises both. */
function renderFromCereal(state) {
  const vehicle = deriveVehicleHudPayload(state);
  const flat = withVehicleHudFields({
    vEgoKph: Number(state.carState?.vEgoCluster ?? state.carState?.vEgo),
    vSetKph: Number(state.carState?.vCruiseCluster),
    isMetric: true,
    gear: vehicle.gear,
    gearStep: vehicle.gearStep,
    latActive: vehicle.lfaActive,
  }, vehicle);
  const data = mapPayload(flat);
  const panel = createSpeedPanel(doc);
  const lfa = createLfaIcon(doc);
  panel.update(data);
  lfa.update(data);
  return {
    data,
    ev: findByClass(panel.el, "chud-t-ev"),
    trafficLights: panel.el.children.filter((node) => (
      (node.getAttribute?.("class") || "").split(/\s+/).includes("chud-speed-traffic")
    )),
    overrideSpeed: findByClass(panel.el, "chud-t-override"),
    overrideLabel: findByClass(panel.el, "chud-t-override-label"),
    speed: findByClass(panel.el, "chud-t-speed"),
    lfa: lfa.el,
  };
}

// 당근비전(라이브): EV 켜짐 + 레인모드 + 감속(카메라) 오버라이드.
test("live and replay traffic lights render from the active planner state", () => {
  const red = renderFromCereal({
    longitudinalPlan: { trafficState: 1 },
    carrotMan: { trafficState: 0 },
  });
  assert.equal(red.trafficLights.length, 2);
  assert.ok(isVisible(red.trafficLights[0]), "red light visible");
  assert.ok(!isVisible(red.trafficLights[1]), "green light hidden");

  const green = renderFromCereal({
    longitudinalPlan: { trafficState: 2 },
    carrotMan: { trafficState: 0 },
  });
  assert.ok(!isVisible(green.trafficLights[0]), "red light hidden");
  assert.ok(isVisible(green.trafficLights[1]), "green light visible");
});

test("live: EV + orange external navigation reason all render", () => {
  const r = renderFromCereal({
    carState: { vEgoCluster: 53, vCruiseCluster: 88, evModeValid: true, evModeActive: true, gearShifter: "drive" },
    carrotMan: { desiredSpeed: 77, desiredSource: "cam" },
  });
  assert.equal(r.speed.textContent, "53");
  assert.ok(isVisible(r.ev), "EV telltale visible");
  assert.equal(r.ev.textContent, "EV");
  assert.ok(isVisible(r.overrideSpeed), "override visible");
  assert.equal(r.overrideSpeed.textContent, "77");
  assert.equal(r.overrideLabel.textContent, "cam");
  assert.equal(r.overrideSpeed.style.fill, COLORS.amber); // orange external navigation (mode 4)
});

test("live: vehicle CAN navigation override renders lavender bump reason", () => {
  const r = renderFromCereal({
    carState: { vEgoCluster: 53, vCruiseCluster: 88, gearShifter: "drive" },
    carrotMan: { desiredSpeed: 77, desiredSource: "hda_bump" },
  });
  assert.ok(isVisible(r.overrideSpeed), "override visible");
  assert.equal(r.overrideSpeed.textContent, "77");
  assert.equal(r.overrideLabel.textContent, "bump");
  assert.equal(r.overrideSpeed.style.fill, COLORS.vehicleNavi);
  assert.equal(r.overrideLabel.style.fill, COLORS.vehicleNavi);
});

// 리플레이: 동일 파이프라인. eco(초록) 오버라이드, EV/레인은 꺼진 케이스로 변형 검증.
test("replay: eco (green) override renders; EV and lane correctly hidden", () => {
  const r = renderFromCereal({
    carState: { vEgoCluster: 60, vCruiseCluster: 88, evModeValid: false, evModeActive: false, gearShifter: "drive" },
    longitudinalPlan: { cruiseTarget: 95 },
  });
  assert.equal(r.speed.textContent, "60");
  assert.ok(!isVisible(r.ev), "EV hidden when not in EV mode");
  assert.ok(isVisible(r.overrideSpeed), "eco override visible");
  assert.equal(r.overrideSpeed.textContent, "95");
  assert.equal(r.overrideLabel.textContent, "eco");
  assert.equal(r.overrideSpeed.style.fill, COLORS.carrot); // green (eco, mode 1)
});

test("pre-drive idle: EV and override are all hidden", () => {
  const r = renderFromCereal({});
  assert.ok(!isVisible(r.ev), "EV hidden");
  assert.ok(!isVisible(r.overrideSpeed), "override hidden");
});

test("LFA keeps a fixed flex footprint", () => {
  assert.match(hudStyleSource, /\.chud-lfa\{[^}]*width:var\(--chud-lfa-size\)[^}]*flex:0 0 auto/s);
});

// mph 표시(비미터)에서도 오버라이드 속도가 변환되는지.
test("non-metric: override speed converts to mph", () => {
  const vehicle = deriveVehicleHudPayload({
    carState: { vCruiseCluster: 120 }, // decel override needs desiredSpeed < set speed
    carrotMan: { desiredSpeed: 100, desiredSource: "section" },
  });
  const data = mapPayload({ isMetric: false, cruiseOverride: vehicle.cruiseOverride, vSetKph: 120 });
  const panel = createSpeedPanel(doc);
  panel.update(data);
  const override = findByClass(panel.el, "chud-t-override");
  assert.equal(override.textContent, String(Math.round(100 * 0.621371))); // 62
  assert.equal(findByClass(panel.el, "chud-t-override-label").textContent, "section");
});

// 센티넬 desiredSpeed(200)는 주황 오버라이드가 되면 안 된다.
test("neutral desiredSpeed (200 sentinel) does not become an override", () => {
  const r = renderFromCereal({
    carState: { vEgoCluster: 53, vCruiseCluster: 88, gearShifter: "drive" },
    carrotMan: { desiredSpeed: 200, desiredSource: "road" },
  });
  assert.ok(!isVisible(r.overrideSpeed), "neutral desiredSpeed must not show an override");
});

test("an expired reason leaves nothing behind while an ended one stays grey", () => {
  const panel = createSpeedPanel(doc);
  const label = findByClass(panel.el, "chud-t-override-label");
  const speed = findByClass(panel.el, "chud-t-override");
  const cruiseOverride = { kph: 40, label: "HDA cam", mode: 3 };
  panel.update(mapPayload({ cruiseOverride }));
  panel.update(mapPayload({ cruiseOverride: null, cruiseOverrideExpired: false }));
  assert.ok(isVisible(label) && isVisible(speed));
  assert.equal(label.style.fill, COLORS.muted);
  panel.update(mapPayload({ cruiseOverride: null, cruiseOverrideExpired: true }));
  assert.ok(!isVisible(label) && !isVisible(speed));
  panel.update(mapPayload({ cruiseOverride: null, cruiseOverrideExpired: false }));
  assert.ok(!isVisible(label), "the old scene does not come back in grey");
});

test("an unknown speed is blank and only a standstill reads zero", () => {
  const panel = createSpeedPanel(doc);
  const shown = () => panel.el.children.find((node) => node.attrs.class === "chud-t-speed");
  panel.update(mapPayload({ vEgoKph: 0 }));
  assert.equal(shown().textContent, "0");
  panel.update(mapPayload({ vEgoKph: null }));
  assert.equal(shown().textContent, "--");
  assert.equal(shown().classList.contains("is-muted"), true);
});
