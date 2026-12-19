import assert from "node:assert/strict";
import test from "node:test";
import { readFileSync } from "node:fs";
import vm from "node:vm";

import { CarrotEgpuModel } from "../src/features/tools/egpu_model.js";

for (const language of ["ko", "en"]) {
  test(`blocked GPU shows cause, next-boot recovery and gated action (${language})`, (t) => {
    const savedDocument = globalThis.document;
    const savedTranslator = globalThis.getUIText;
    t.after(() => { globalThis.document = savedDocument; globalThis.getUIText = savedTranslator; });
    let strings;
    vm.runInNewContext(readFileSync(new URL(`../js/translations/${language}.js`, import.meta.url), "utf8"), {
      window: { CarrotTranslations: { register(_language, translation) { strings = translation.strings; } } },
    });
    const elements = new Map();
    globalThis.document = { getElementById(id) {
      if (!elements.has(id)) elements.set(id, { dataset: {}, style: {}, classList: { toggle() {} } });
      return elements.get(id);
    } };
    globalThis.getUIText = (key, fallback) => strings[key] || fallback;
    const status = { available: true, state: "error", error_code: "rejected", rejection: {
      blocked: true, can_request: false, reason: "device_restart_required", phase: "boot_validation", error: "RuntimeError: Device hang detected",
    } };
    CarrotEgpuModel.render(status);
    assert.ok(elements.get("egpuModelDetail").textContent.includes(strings.egpu_model_blocked_device));
    assert.match(elements.get("egpuModelDetail").textContent, /boot_validation: RuntimeError: Device hang detected/);
    assert.equal(elements.get("btnEgpuRetryVerification").hidden, false);
    assert.equal(elements.get("btnEgpuRetryVerification").disabled, true);
    assert.equal(elements.get("egpuModelDiagnostics").hidden, false);
    status.rejection.can_request = true;
    CarrotEgpuModel.render(status);
    assert.equal(elements.get("btnEgpuRetryVerification").disabled, false);
    status.rejection.retry_pending = true;
    CarrotEgpuModel.render(status);
    assert.equal(elements.get("btnEgpuRetryVerification").disabled, true);
    assert.equal(elements.get("egpuModelRecovery").textContent, strings.egpu_model_retry_pending);
    CarrotEgpuModel.render({ ...status, active: true, state: "compiled", error_code: null });
    assert.equal(elements.get("btnEgpuRetryVerification").hidden, true);
  });
}

test("delivery failures explain automatic recovery and installed files do not imply active inference", (t) => {
  const saved = globalThis.document;
  t.after(() => { globalThis.document = saved; });
  const elements = new Map();
  globalThis.document = { getElementById(id) {
    if (!elements.has(id)) elements.set(id, { dataset: {}, style: {}, classList: { toggle() {} } });
    return elements.get(id);
  } };
  CarrotEgpuModel.render({ available: true, state: "waiting_for_network", error_code: "dns",
    detail: "Temporary failure in name resolution", can_restart: false });
  assert.match(elements.get("egpuModelState").textContent, /automatic retry/);
  assert.match(elements.get("egpuModelDetail").textContent, /resolve.*retry is automatic/);
  assert.doesNotMatch(elements.get("egpuModelDetail").textContent, /Temporary failure/);
  assert.equal(elements.get("egpuModelRecovery").hidden, true);
  assert.equal(elements.get("btnEgpuCompileRestart").hidden, true);
  CarrotEgpuModel.render({ available: true, state: "installed", compiled: true, active: false });
  assert.match(elements.get("egpuModelState").textContent, /next start/);
  assert.doesNotMatch(elements.get("egpuModelState").textContent, /running/);
  assert.equal(elements.get("btnEgpuCompileRestart").hidden, true);
  CarrotEgpuModel.render({ available: true, state: "compiled", compiled: true, active: true });
  assert.equal(elements.get("egpuModelState").textContent, "eGPU running");
  CarrotEgpuModel.render({ available: true, state: "error", error_code: "runtime", active: false });
  assert.match(elements.get("egpuModelDetail").textContent, /internal model is selected/);
  for (const [error_code, expected] of [["pcie", /connection could not start/], ["timeout", /too long to respond/], ["usb", /Communication.*interrupted/]]) {
    CarrotEgpuModel.render({ available: true, state: "error", error_code, active: false, compiled: true,
      detail: "Last worker stage: load_model" });
    assert.match(elements.get("egpuModelDetail").textContent, expected);
    assert.match(elements.get("egpuModelDetail").textContent, /internal model is selected/);
    assert.doesNotMatch(elements.get("egpuModelDetail").textContent, /load_model|worker|contains the cause/);
    assert.equal(elements.get("egpuModelState").textContent, "eGPU unavailable");
    assert.equal(elements.get("egpuModelRecovery").hidden, false);
    assert.match(elements.get("egpuModelRecovery").textContent, /parked.*User \/ System.*Reboot once.*screenshot/);
    assert.equal(elements.get("btnEgpuCompileRestart").hidden, true);
  }
  // The worker could not start (2026-11-30: no pyserial): the reason shows and restart stays usable.
  CarrotEgpuModel.render({ available: true, state: "error", error_code: "environment", active: false, compiled: true,
    detail: "ModuleNotFoundError: No module named 'serial'", can_restart: true });
  assert.match(elements.get("egpuModelDetail").textContent, /model itself is fine.*No module named 'serial'/);
  assert.equal(elements.get("egpuModelState").textContent, "eGPU unavailable");
  assert.equal(elements.get("egpuModelRecovery").hidden, false);
  assert.equal(elements.get("btnEgpuCompileRestart").hidden, false);
  assert.equal(elements.get("btnEgpuCompileRestart").disabled, false);
  CarrotEgpuModel.render({ available: true, state: "compiled", compiled: true, active: true });
  assert.equal(elements.get("egpuModelRecovery").hidden, true);
  assert.equal(elements.get("egpuModelRecovery").textContent, "");
  CarrotEgpuModel.render({ available: true, state: "recovering", compiled: true, active: false });
  assert.match(elements.get("egpuModelState").textContent, /reconnecting/);
  assert.match(elements.get("egpuModelDetail").textContent, /internal model.*three times/);
  assert.equal(elements.get("btnEgpuCompileRestart").hidden, true);
  CarrotEgpuModel.render({ available: true, state: "recovery_ready", compiled: true, active: false });
  assert.equal(elements.get("egpuModelState").textContent, "eGPU READY");
  assert.match(elements.get("egpuModelDetail").textContent, /Test calculations passed.*internal model/);
  CarrotEgpuModel.render({ available: true, state: "recovery_stopped", compiled: true, active: false });
  assert.match(elements.get("egpuModelDetail").textContent, /internal model.*parked/);
  CarrotEgpuModel.render({ available: true, state: "error", error_code: "future_code", detail: "internal stack trace" });
  assert.match(elements.get("egpuModelDetail").textContent, /screenshot/);
  assert.doesNotMatch(elements.get("egpuModelDetail").textContent, /future_code|stack trace/);
  CarrotEgpuModel.render({ available: true, state: "error", error_code: "rejected", compiled: false, can_restart: false });
  assert.equal(elements.get("btnEgpuCompileRestart").hidden, true);
  assert.equal(elements.get("egpuModelDiagnostics").hidden, false);
  assert.match(elements.get("egpuModelDetail").textContent, /download the diagnostics/);
  CarrotEgpuModel.render({ available: true, state: "compiled", compiled: true, active: true });
  assert.equal(elements.get("egpuModelDiagnostics").hidden, true);
});

test("Korean timeout guidance names the actual reboot menu without exposing worker details", (t) => {
  const savedDocument = globalThis.document;
  const savedTranslator = globalThis.getUIText;
  t.after(() => {
    globalThis.document = savedDocument;
    if (savedTranslator === undefined) delete globalThis.getUIText;
    else globalThis.getUIText = savedTranslator;
  });
  let strings;
  vm.runInNewContext(readFileSync(new URL("../js/translations/ko.js", import.meta.url), "utf8"), {
    window: { CarrotTranslations: { register(_language, translation) { strings = translation.strings; } } },
  });
  const elements = new Map();
  globalThis.document = { getElementById(id) {
    if (!elements.has(id)) elements.set(id, { dataset: {}, style: {}, classList: { toggle() {} } });
    return elements.get(id);
  } };
  globalThis.getUIText = (key, fallback) => strings[key] || fallback;
  CarrotEgpuModel.render({ available: true, state: "error", compiled: true, error_code: "timeout",
    detail: "Last worker stage: load_model", can_restart: false });
  assert.equal(elements.get("egpuModelState").textContent, "eGPU 사용 중단");
  assert.equal(elements.get("egpuModelDetail").textContent, "eGPU 응답이 늦어 내부 모델을 선택했습니다.");
  const recovery = elements.get("egpuModelRecovery");
  assert.equal(recovery.hidden, false);
  assert.ok(recovery.textContent.includes(strings.nordic_device + " 탭 상단"));
  assert.ok(recovery.textContent.includes(strings.reboot));
  assert.match(recovery.textContent, /주차 후.*한 번.*다시 발생하면/);
});

test("model update card shows download progress before compilation is available", (t) => {
  const elements = new Map();
  const previousDocument = Object.getOwnPropertyDescriptor(globalThis, "document");
  t.after(() => {
    if (previousDocument) Object.defineProperty(globalThis, "document", previousDocument);
    else delete globalThis.document;
  });
  globalThis.document = {
    getElementById(id) {
      if (!elements.has(id)) elements.set(id, { dataset: {}, style: {}, classList: { toggle() {} } });
      return elements.get(id);
    },
  };
  const status = {
    available: true, state: "downloading", model_id: "new-model", compiled: false, can_restart: false,
    downloaded_bytes: 50 * 1024 * 1024, total_bytes: 200 * 1024 * 1024, progress: 25,
  };
  CarrotEgpuModel.render(status);
  assert.equal(elements.get("egpuModelState").textContent, "Downloading");
  assert.equal(elements.get("egpuModelProgress").hidden, false);
  assert.equal(elements.get("egpuModelProgressBar").style.width, "25%");
  assert.equal(elements.get("egpuModelAmount").textContent, "50.0 MB / 200.0 MB · 25.0%");
  assert.equal(elements.get("btnEgpuCompileRestart").hidden, true);

  CarrotEgpuModel.render({ ...status, state: "verifying", progress: 100 });
  assert.equal(elements.get("egpuModelState").textContent, "Verifying download");
  assert.equal(elements.get("btnEgpuCompileRestart").hidden, true);

  CarrotEgpuModel.render({ ...status, state: "ready", progress: 100, can_restart: true });
  assert.equal(elements.get("egpuModelState").textContent, "Ready to compile");
  assert.equal(elements.get("btnEgpuCompileRestart").hidden, false);
  assert.equal(elements.get("btnEgpuCompileRestart").disabled, false);
});


for (const [language, label] of [["ko", "eGPU 준비 중"], ["en", "Preparing eGPU"], ["zh", "eGPU 准备中"]]) {
  test(`eGPU start shows its percent and falls back without one (${language})`, (t) => {
    const savedDocument = globalThis.document;
    const savedTranslator = globalThis.getUIText;
    t.after(() => { globalThis.document = savedDocument; globalThis.getUIText = savedTranslator; });
    let strings;
    vm.runInNewContext(readFileSync(new URL(`../js/translations/${language}.js`, import.meta.url), "utf8"), {
      window: { CarrotTranslations: { register(_language, translation) { strings = translation.strings; } } },
    });
    const elements = new Map();
    globalThis.document = { getElementById(id) {
      if (!elements.has(id)) elements.set(id, { dataset: {}, style: {}, classList: { toggle() {} } });
      return elements.get(id);
    } };
    globalThis.getUIText = (key, fallback) => strings[key] || fallback;
    const show = (status) => {
      CarrotEgpuModel.render({ available: true, state: "recovering", compiled: true, active: false, ...status });
      return [elements.get("egpuModelState").textContent, elements.get("egpuModelProgress").hidden,
        elements.get("egpuModelProgressBar").style.width];
    };
    assert.deepEqual(show({ egpu_progress: 64 }), [`${label} · 64%`, false, "64%"]);
    assert.deepEqual(show({ egpu_progress: 0 }), [`${label} · 0%`, false, "0%"]);
    const old = strings.egpu_model_recovering || "eGPU reconnecting";
    assert.deepEqual(show({ egpu_progress: null }).slice(0, 2), [old, true]);
    assert.deepEqual(show({}).slice(0, 2), [old, true]);
    const [running, hidden] = show({ state: "compiled", active: true, egpu_progress: 64 });
    assert.ok(!running.includes("64") && hidden);
  });
}
