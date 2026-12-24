// Data partition usage in the device info dialog (/api/tools/storage).
const PARTS = Object.freeze([
  ["software", "Software"],
  ["carrot", "Carrot data"],
  ["logs", "Drive logs"],
  ["video", "Drive video"],
  ["screen", "Screen recordings"],
]);
const UNITS = Object.freeze({ GiB: 2 ** 30, GB: 1e9 });

let unit = "GiB";

function uiText(key, fallback, vars) {
  if (typeof globalThis.getUIText === "function") return globalThis.getUIText(key, fallback, vars);
  return fallback.replace("{minutes}", vars?.minutes);
}

export function formatStorage(bytes, name) {
  const amount = (bytes / UNITS[name]).toFixed(1);
  return `${bytes > 0 && amount === "0.0" ? "<0.1" : amount} ${name}`;
}

// Parts in display order; "other" is what the known folders do not explain.
// `parts` is null while only the totals are known.
export function storageModel({ total, free, sizes, age_seconds: age, driving } = {}) {
  if (!(total > 0) || !(free >= 0) || free > total) return null;
  const model = { total, free, parts: null, driving: driving === true, ageMinutes: Math.floor((age || 0) / 60) };
  if (!sizes) return model;
  let remaining = total - free;
  model.parts = PARTS.map(([key, label]) => {
    const bytes = Math.min(remaining, Math.max(0, Number(sizes[key]) || 0));
    remaining -= bytes;
    return { key, label, bytes };
  });
  model.parts.push({ key: "other", label: "Other", bytes: remaining });
  return model;
}

function create(document, tag, className, text) {
  const node = document.createElement(tag);
  node.className = className;
  if (text != null) node.textContent = text;
  return node;
}

function note(model) {
  if (!model.driving) return "";
  if (!model.parts) return uiText("storage_driving", "Not sorted while driving. Open this again after parking.");
  return model.ageMinutes > 0
    ? uiText("storage_cached", "Sorted {minutes} min ago. Not updated while driving.", { minutes: model.ageMinutes })
    : "";
}

export function renderStorage(host, model) {
  const document = host.ownerDocument;
  const head = create(document, "div", "tools-storage__head");
  const free = create(document, "strong", "tools-storage__free");
  const total = create(document, "span", "tools-storage__total");
  const toggle = create(document, "button", "tools-device-info__copy tools-storage__unit");
  toggle.type = "button";
  const copy = create(document, "div", "tools-storage__copy");
  copy.append(free, total);
  head.append(copy, toggle);

  const bar = create(document, "div", "tools-storage__bar");
  bar.setAttribute("aria-hidden", "true");
  const legend = create(document, "ul", "tools-storage__legend");
  const values = [];
  const segments = model.parts || [{ key: "used", bytes: model.total - model.free }];
  for (const { key, bytes } of segments) {
    if (!(bytes > 0)) continue;
    const segment = create(document, "span", "tools-storage__segment");
    segment.dataset.part = key;
    segment.style.flexGrow = String(bytes / model.total);
    bar.append(segment);
  }
  const rest = create(document, "span", "tools-storage__rest");
  rest.style.flexGrow = String(model.free / model.total);
  bar.append(rest);
  for (const { key, label, bytes } of model.parts || []) {
    const item = create(document, "li", "tools-storage__item");
    item.dataset.part = key;
    const value = create(document, "b", "tools-storage__value");
    values.push([value, bytes]);
    item.append(create(document, "span", "tools-storage__label", uiText(`storage_${key}`, label)), value);
    legend.append(item);
  }

  function paintUnits() {
    const next = unit === "GiB" ? "GB" : "GiB";
    free.textContent = `${uiText("storage_free", "Free")} ${formatStorage(model.free, unit)}`;
    total.textContent = `${uiText("storage_total", "Total")} ${formatStorage(model.total, unit)}`;
    toggle.textContent = `⇄ ${next}`;
    toggle.setAttribute("aria-label", `${uiText("storage_unit", "Change unit")}: ${next}`);
    for (const [value, bytes] of values) value.textContent = formatStorage(bytes, unit);
  }
  toggle.addEventListener("click", () => {
    unit = unit === "GiB" ? "GB" : "GiB";
    paintUnits();
  });
  paintUnits();

  const message = note(model);
  host.replaceChildren(head, bar);
  if (model.parts) host.append(legend);
  if (message) host.append(create(document, "p", "tools-storage__note", message));
}

export function storageSection() {
  return `<section class="tools-device-info__section" data-tools-storage><h3 class="tools-device-info__sectionTitle">${uiText("storage_title", "Storage")}</h3><div class="tools-device-info__list tools-storage" role="group" aria-live="polite"><p class="tools-storage__note">${uiText("storage_loading", "Checking storage…")}</p></div></section>`;
}

// The first read after a minute walks the device, so the dialog opens before it.
export async function loadStorage(root, readJson) {
  const section = root?.querySelector?.("[data-tools-storage]");
  if (!section) return;
  let model = null;
  try {
    model = storageModel(await readJson("/api/tools/storage"));
  } catch {}
  if (!section.isConnected) return;
  if (model) renderStorage(section.querySelector(".tools-storage"), model);
  else section.remove();
}
