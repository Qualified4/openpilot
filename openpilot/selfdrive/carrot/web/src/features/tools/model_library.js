"use strict";
const EN = {
  title: "External driving model", internal: "Internal model",
  internal_help: "The comma's own driving model, used when no eGPU runs the model. Applies from the next ignition.",
  internal_saved: "Saved. The internal model changes at the next ignition.",
  internal_running: "Last drive ran", internal_pending: "applies at the next ignition",
  internal_failed: "could not be loaded; the drive ran on CD210", internal_failed_short: "failed",
  internal_unavailable: "not installed",
  help: "The selected eGPU model applies after the next reboot.",
  change: "Change model", close: "Close", pending_apply: "Apply after restart",
  current: "eGPU this boot", next: "Model", saved: "Saved. eGPU: reboot to apply.",
  noo: "NOO supported", no_noo: "NOO not supported", shared: "N16 supports navigation inputs. Flip Flop, Light speed and Light speed 2 do not.",

};
function t(key) { return typeof getUIText === "function" ? getUIText(`model_library_${key}`, EN[key]) : EN[key]; }
function text(tag, value) { const e = document.createElement(tag); e.textContent = value; return e; }
async function action(kind, model) {
  try {
    const response = await postJson("/api/egpu/model/library", { action: kind, model });
    renderLibrary(response.library, true);
    if (typeof showAppToast === "function") showAppToast(t(kind === "internal" ? "internal_saved" : "saved"));
    globalThis.CarrotEgpuModel?.refresh();
    return true;
  } catch (error) {
    if (typeof showAppToast === "function") showAppToast(error?.message || String(error), { tone: "error" });
    return false;
  }
}
function internalModelName(internal, id) {
  return internal?.models?.find(m => m.id === id)?.name || id || "CD210";
}
// What drivingd loaded on the last start (`internal_model.last`), so a
// choice that failed to load is visible without reading logs.
function internalLastLine(internal) {
  const last = internal?.last;
  if (!last?.running) return "";
  const running = `${t("internal_running")}: ${internalModelName(internal, last.running)}`;
  if (last.error) return `${running} · ${internalModelName(internal, last.selected)} ${t("internal_failed")} (${last.error})`;
  if (last.selected !== internal.selected) return `${running} · ${internalModelName(internal, internal.selected)} ${t("internal_pending")}`;
  return running;
}
export function renderLibrary(library, force = false, activeModel = null) {
  if (!library?.models) return;
  const root = document.getElementById("externalModelLibrary");
  if (!root) return;
  root.hidden = false;
  const dialog = document.getElementById("modelLibraryDialog");
  const editor = document.getElementById("modelLibraryEditor");
  // Keep the submitted choice stable until its response arrives.
  if (!force && (editor.dataset.busy || editor.querySelector("select")?.disabled)) return;
  const effective = library.models.find(m => m.id === library.effective);
  const effectiveName = effective?.name || library.effective_name || library.effective;
  if (!root.querySelector("button")) {
    const summary = text("div", "");
    summary.className = "model-library__summary";
    summary.append(text("strong", ""), text("p", ""));
    const button = text("button", "");
    button.id = "btnChangeModel";
    button.type = "button";
    button.className = "btn";
    button.setAttribute("aria-haspopup", "dialog");
    button.setAttribute("aria-controls", "modelLibraryDialog");
    const backdrop = document.getElementById("modelLibraryBackdrop");
    const close = () => {
      dialog.hidden = true;
      if (backdrop) backdrop.hidden = true;
      globalThis.CarrotUI?.dialog?.endOverlay(dialog);
    };
    button.addEventListener("click", () => {
      globalThis.CarrotUI?.dialog?.beginOverlay(dialog, close);
      dialog.hidden = false;
      if (backdrop) backdrop.hidden = false;
      globalThis.syncModalBodyLock?.();
    });
    root.append(summary, button);
    document.getElementById("btnCloseModelLibrary").addEventListener("click", close);
    backdrop?.addEventListener("click", close);
  }
  const selected = library.models.find(m => m.id === library.selected);
  root.querySelector("strong").textContent = activeModel || selected?.name || library.selected;
  const card = document.getElementById("egpuModelCard");
  const internal = library.internal_model;
  const internalName = internalModelName(internal, internal?.selected);
  const failed = internal?.last?.error && internal.last.selected === internal.selected;
  const state = card && !card.hidden ? document.getElementById("egpuModelState").textContent
    : `${t("internal")}: ${failed ? `CD210 · ${internalName} ${t("internal_failed_short")}` : internalName}`;
  const amount = card && !card.hidden ? document.getElementById("egpuModelAmount").textContent : "";
  root.querySelector("p").textContent = library.reboot_required
    ? `${t("pending_apply")} · ${t("current")} ${effectiveName} · ${state}`
    : [state, amount].filter(Boolean).join(" · ");
  root.dataset.state = card?.dataset.state || "";
  root.querySelector("button").textContent = t("change");
  document.getElementById("modelLibraryTitle").textContent = t("title");
  document.getElementById("btnCloseModelLibrary").textContent = t("close");
  const signature = JSON.stringify([library.models, library.selected, library.effective,
    library.effective_name, library.effective_noo, library.reboot_required, internal,
    t("title")]);
  if (!force && editor.dataset.signature === signature) return;
  editor.dataset.signature = signature;
  const internalSection = text("section", "");
  internalSection.className = "model-library__section";
  const externalSection = text("section", "");
  externalSection.className = "model-library__section";
  editor.replaceChildren(internalSection, externalSection);
  internalSection.append(text("h3", t("internal")));
  if (internal?.models?.length) {
    const internalLabel = text("label", t("internal"));
    const internalSelect = document.createElement("select");
    internalSelect.setAttribute("aria-label", t("internal"));
    for (const model of internal.models) {
      // A bundle that is not on the device cannot run; keep it visible but not selectable.
      const option = text("option", model.available === false ? `${model.name} (${t("internal_unavailable")})` : model.name);
      if (model.available === false && model.id !== internal.selected) option.disabled = true;
      option.value = model.id;
      internalSelect.append(option);
    }
    internalSelect.value = internal.selected;
    internalLabel.append(internalSelect);
    internalSelect.addEventListener("change", async () => {
      internalSelect.disabled = true;
      editor.dataset.busy = "1";
      const saved = await action("internal", internalSelect.value);
      delete editor.dataset.busy;
      if (!saved) renderLibrary(library, true, activeModel);
      internalSelect.disabled = false;
    });
    internalSection.append(internalLabel);
    const lastLine = internalLastLine(internal);
    if (lastLine) internalSection.append(text("p", lastLine));
    internalSection.append(text("p", t("internal_help")));
  } else {
    internalSection.append(text("p", `${t("internal")}: ${internalName}`));
  }
  externalSection.append(text("h3", t("title")), text("p", t("help")));
  externalSection.append(text("p", `${t("current")} ${effectiveName} · ${t((effective?.noo ?? library.effective_noo) ? "noo" : "no_noo")}`));
  const label = text("label", t("next"));
  const select = document.createElement("select");
  select.setAttribute("aria-label", t("next"));
  for (const model of library.models) {
    const option = text("option", `${model.name} · ${t(model.noo ? "noo" : "no_noo")}`);
    option.value = model.id;
    select.append(option);
  }
  select.value = library.selected;
  label.append(select);
  select.addEventListener("change", async () => {
    select.disabled = true;
    editor.dataset.busy = "1";
    const saved = await action("select", select.value);
    delete editor.dataset.busy;
    if (!saved) renderLibrary(library, true, activeModel);
    select.disabled = false;
  });
  externalSection.append(label);
  externalSection.append(text("p", t("shared")));
  if (library.reboot_required) externalSection.append(text("p", t("saved")));
}
