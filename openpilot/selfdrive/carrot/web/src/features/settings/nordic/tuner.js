import { directRulerValue, displayRaw, nordicDefault, rulerBounds, snapRulerValue, stepRulerValue } from "./display.js";

function topCar(x, y, angle = 0, opacity = 1) {
  return `<image href="/assets/sonata-top.webp" x="-26" y="-14" width="52" height="28"
    transform="translate(${x} ${y}) rotate(${angle})" opacity="${opacity}"/>`;
}

// Each diagram is relative to the setting's range, independent of live sensors.
function roadSvg(model, value, fraction, text, escape) {
  const amber = "var(--nordic-mark, var(--nordic-accent))";
  const road = "var(--nordic-raised)";
  const line = "var(--nordic-road-line)";
  const caption = escape(model.label(value));
  let body;
  if (model.viz === "gap") {
    const gap = 36 + fraction * 116;
    const left = 200 - gap / 2;
    const right = left + gap;
    return `<svg viewBox="0 0 400 88" role="img" aria-label="${caption}">
      <path d="M0 3H400M0 85H400" stroke="${line}" stroke-width="1.5" stroke-dasharray="22 15"/>
      <rect x="${left}" y="26" width="${gap}" height="36" fill="${amber}" opacity=".12"/>
      <path d="M${left} 22v44M${right} 22v44M${left} 44H${right}" stroke="${amber}" stroke-width="1.5"/>
      <path d="M${left} 44l8-4v8ZM${right} 44l-8-4v8Z" fill="${amber}"/>
      <image href="/assets/sonata-aero-top.webp" x="${left - 121}" y="12" width="118" height="64"/>
      <image href="/assets/sonata-top.webp" x="${right + 3}" y="12" width="118" height="64" class="fold-lead"/>
    </svg>`;
  }
  if (model.viz === "camera") {
    const ahead = 125 + fraction * 138;
    const mark = `<path d="M${ahead} 22v44" stroke="${amber}" stroke-width="2" stroke-dasharray="4 4"/>`;
    body = `<rect y="8" width="320" height="72" rx="8" fill="${road}"/>
      <path d="M14 20H306M14 68H306" stroke="${line}" stroke-width="2" stroke-dasharray="14 12"/>
      ${topCar(46, 44)}${mark}
      <path d="M74 94H${ahead - 28}M74 89v10M${ahead - 28} 89v10" stroke="${line}"/>
      <text x="${(ahead + 46) / 2}" y="113" text-anchor="middle">${caption}</text>`;
  } else if (model.viz === "lane") {
    const y = x => 58 + 21 * Math.exp(-fraction * 9 * (x - 42) / 260);
    const path = Array.from({ length: 27 }, (_, i) => `${i ? "L" : "M"}${42 + 10 * i} ${y(42 + 10 * i).toFixed(1)}`).join("");
    body = `<rect y="6" width="320" height="106" rx="8" fill="${road}"/>
      <path d="M14 22H306M14 96H306" stroke="${line}" stroke-width="2"/>
      <path d="M14 58H306" stroke="${line}" stroke-dasharray="3 9"/>
      <path d="${path}" fill="none" stroke="${amber}" stroke-width="3"/>
      ${topCar(48, y(48), -fraction * 27)}${topCar(282, y(282), 0, .35)}`;
  } else {
    const depth = model.viz === "early" ? (0.35 - fraction) * 30 : fraction * 19;
    const track = "M8 92C140 92 216 80 307 16";
    const path = `M8 92C140 92 216 ${80 + depth} 307 16`;
    body = `<path d="${track}" stroke="${line}" stroke-width="48" fill="none"/>
      <path d="${track}" stroke="${road}" stroke-width="44" fill="none"/>
      <path d="${track}" stroke="${line}" stroke-dasharray="3 9" fill="none"/>
      <path d="${path}" stroke="${amber}" stroke-width="3" ${model.viz === "speed" ? `stroke-dasharray="3 ${5 + fraction * 13}" stroke-linecap="round"` : ""} fill="none"/>
      ${topCar(50, 90, -4)}
      <text x="14" y="23">${caption}</text>`;
  }
  return `<svg viewBox="0 0 320 118" role="img" aria-label="${escape(text("nordic_preview", "Illustrative setting preview"))}">${body}</svg>`;
}

export function createNordicTuner({ document, def, model, title, text, escape, initial, commit, invalid }) {
  const { min, max, step } = rulerBounds(def);
  const trackSize = (max - min) / step;
  const distance = def.name === "StopDistanceCarrot";
  const tickWidth = distance && document.defaultView?.matchMedia?.("(min-width: 850px)").matches ? 5 : 10;
  const tickCount = Math.min(1000, trackSize);
  const rulerScale = tickCount / trackSize;
  const rawDefault = Number(nordicDefault(def));
  const clampedDefault = Math.max(min, Math.min(max, rawDefault));
  const root = document.createElement("section");
  root.className = distance ? "nordic-tuner fold-tuner" : "nordic-tuner";
  root.innerHTML = `
    ${model.viz ? '<div class="nordic-road"></div>' : ""}
    <div class="nordic-number"><strong></strong><small></small></div>
    <p class="nordic-compare"></p>
    <div class="nordic-ruler" role="slider" aria-label="${escape(title)}">
      <div class="nordic-ticks" aria-hidden="true"><i>${escape(text("nordic_default_mark", "Default"))}</i></div><span class="nordic-needle" aria-hidden="true"></span>
    </div>
    <div class="nordic-ends">
      <span>${escape(model.lower || model.label(min))}</span>
      <span>${escape(text("nordic_compare", "Default {value}", { value: model.label(clampedDefault) }))}</span>
      <span>${escape(model.upper || model.label(max))}</span>
    </div>
    <div class="hybrid-tuner-entry">
      <label><span>${escape(text("hybrid_direct", "Enter a number"))}</span>
        <span class="hybrid-tuner-field">
        <input class="input-text" inputmode="${min < 0 ? "text" : "decimal"}" autocomplete="off">
        <small>${escape(model.suffix || "")}</small>
        </span>
      </label>
      <button type="button" class="btn hybrid-primary" data-save>${escape(text("save", "Save"))}</button>
      <p data-input-status role="status"></p>
    </div>
    <div class="nordic-steps">${[-5, -1, 1, 5].map(ticks => `<button type="button" class="btn" data-ticks="${ticks}">${escape(text("nordic_ticks", "{steps} steps", { steps: (ticks > 0 ? "+" : "−") + Math.abs(ticks) }))}</button>`).join("")}</div>
  `;
  const number = root.querySelector(".nordic-number");
  const valueText = number.querySelector("strong");
  const unitText = number.querySelector("small");
  const compare = root.querySelector(".nordic-compare");
  const input = root.querySelector(".hybrid-tuner-entry input");
  const saveButton = root.querySelector("[data-save]");
  const inputStatus = root.querySelector("[data-input-status]");
  const ruler = root.querySelector(".nordic-ruler");
  const strip = root.querySelector(".nordic-ticks");
  const visual = root.querySelector(".nordic-road");
  const buttons = [...root.querySelectorAll("[data-ticks]")];
  if (distance) {
    const controls = document.createElement("div");
    controls.className = "fold-adjust";
    number.before(controls);
    controls.append(buttons[1], number, buttons[2]);
    for (const button of [buttons[1], buttons[2]]) {
      button.setAttribute("aria-label", button.textContent);
      button.textContent = button === buttons[1] ? "−" : "+";
    }
    const extra = document.createElement("details");
    extra.className = "fold-extra";
    extra.innerHTML = `<summary>${escape(text("hybrid_direct", "Enter a number"))}</summary>`;
    extra.append(root.querySelector(".hybrid-tuner-entry"), root.querySelector(".nordic-steps"), compare, root.querySelector(".nordic-ends"));
    root.appendChild(extra);
    number.setAttribute("role", "button");
    number.tabIndex = 0;
    number.onclick = () => { extra.open = true; input.focus(); input.select(); };
    number.onkeydown = event => {
      if (event.key !== "Enter" && event.key !== " ") return;
      event.preventDefault();
      number.click();
    };
    ruler.tabIndex = 0;
    ruler.addEventListener("keydown", event => {
      if (event.key !== "ArrowLeft" && event.key !== "ArrowRight") return;
      event.preventDefault();
      void save(stepRulerValue(stored, event.key === "ArrowLeft" ? -1 : 1, def));
    });
  }
  const position = value => (Math.max(min, Math.min(max, value)) - min) / step * rulerScale * tickWidth;
  if (distance) strip.style.setProperty("--tick-width", tickWidth + "px");
  strip.style.width = `${tickCount * tickWidth + 1}px`;
  strip.querySelector("i").style.left = `${position(clampedDefault)}px`;
  const labels = [strip.querySelector("i")];
  const labelEvery = distance || tickCount > 80 ? 10 : 5;
  for (let tick = 0; tick <= tickCount; tick += labelEvery) {
    const raw = min + tick * step / rulerScale;
    if (raw > 0 && raw < def.nonzero_min) continue;
    const label = document.createElement("span");
    label.style.left = `${tick * tickWidth}px`;
    label.textContent = model.entryText(snapRulerValue(raw, def));
    if (distance) {
      label.textContent = String(Number(label.textContent));
      label.dataset.value = String(min + tick * step);
    }
    strip.appendChild(label);
    labels.push(label);
  }
  ruler.setAttribute("aria-valuemin", model.number(min));
  ruler.setAttribute("aria-valuemax", model.number(max));

  let stored = Number(displayRaw(def, initial));
  let preview = stored;
  let drag = null;
  let saving = false;
  let dirty = false;
  let composing = false;
  let labelFrame = null;
  function updateTickVisibility() {
    const { left, right } = ruler.getBoundingClientRect();
    if (right <= left) return;
    for (const label of labels) {
      const range = label.getBoundingClientRect();
      label.style.visibility = range.left < left + 8 || range.right > right - 8 ? "hidden" : "";
    }
  }
  function directValue() {
    const raw = input.value.trim().replace(",", ".").replace("−", "-");
    if (!/^-?(?:\d+(?:\.\d*)?|\.\d+)$/u.test(raw)) return null;
    const parsed = Number(raw) * model.scale;
    if (!Number.isFinite(parsed) || parsed < min || parsed > max) return null;
    return { parsed, value: directRulerValue(parsed, def) };
  }

  function paintInput() {
    if (!dirty) input.value = model.number(stored);
    input.disabled = saving;
    const direct = directValue();
    saveButton.disabled = saving || composing || !direct || direct.value === stored;
    inputStatus.textContent = saving ? text("hybrid_saving", "Saving…")
      : dirty && !direct && !composing
        ? text("setting_value_invalid", "Enter a valid number.") + ` · ${model.label(min)} – ${model.label(max)}`
        : direct && Math.abs(direct.parsed - direct.value) > 1e-6
        ? text("hybrid_adjusted", "Will save {value}", { value: model.label(direct.value) }) : "";
  }

  function paint(value) {
    preview = value;
    const label = model.label(value);
    const numericLabel = model.number(value);
    const showUnit = Boolean(model.suffix && label.startsWith(numericLabel) && label.endsWith(model.suffix));
    valueText.textContent = showUnit ? numericLabel : label;
    unitText.textContent = showUnit ? model.suffix : "";
    if (distance) {
      number.setAttribute("aria-label", label + " · " + text("hybrid_direct", "Enter a number"));
      for (const tick of labels) tick.classList.toggle("fold-current", tick.dataset.value === String(value));
    }
    const direction = value < rawDefault ? model.lower : model.upper;
    const difference = model.number(Math.abs(value - rawDefault));
    compare.textContent = value === rawDefault
      ? text("nordic_at_default", "At default")
      : direction
        ? text("nordic_difference", "{value} {direction} than default", {
          value: [difference, model.suffix].filter(Boolean).join(" "), direction,
        })
        : text("nordic_compare", "Default {value}", { value: model.label(rawDefault) });
    ruler.setAttribute("aria-valuenow", model.number(Math.max(min, Math.min(max, value))));
    ruler.setAttribute("aria-valuetext", label);
    strip.style.transform = `translateX(${-position(value)}px)`;
    if (labelFrame === null && document.defaultView) {
      labelFrame = document.defaultView.requestAnimationFrame(() => {
        labelFrame = null;
        updateTickVisibility();
      });
    }
    ruler.setAttribute("aria-disabled", String(saving));
    paintInput();
    buttons.forEach(button => {
      button.disabled = saving || stepRulerValue(value, Number(button.dataset.ticks), def) === value;
    });
    if (visual) visual.innerHTML = roadSvg(model, value, (Math.max(min, Math.min(max, value)) - min) / (max - min), text, escape);
  }

  async function save(value) {
    if (saving || value === stored || !root.isConnected) return paint(stored);
    saving = true;
    paint(value);
    try {
      const confirmed = await commit(value);
      if (confirmed != null) {
        stored = Number(displayRaw(def, confirmed));
        dirty = false;
      }
    } finally {
      saving = false;
      paint(stored);
    }
  }

  ruler.addEventListener("pointerdown", event => {
    if (!event.isPrimary || event.button !== 0 || saving) return;
    event.stopPropagation();
    drag = { id: event.pointerId, x: event.clientX, value: stored };
    ruler.setPointerCapture(event.pointerId);
  });
  ruler.addEventListener("pointermove", event => {
    if (drag?.id !== event.pointerId) return;
    const ticks = Math.round((drag.x - event.clientX) / tickWidth);
    paint(ticks ? stepRulerValue(drag.value, ticks, def) : drag.value);
  });
  ruler.addEventListener("pointerup", event => {
    if (drag?.id !== event.pointerId) return;
    drag = null;
    void save(preview);
  });
  for (const eventName of ["pointercancel", "lostpointercapture"]) {
    ruler.addEventListener(eventName, event => {
      if (drag?.id !== event.pointerId) return;
      drag = null;
      paint(stored);
    });
  }
  for (const button of buttons) {
    button.addEventListener("click", () => void save(stepRulerValue(stored, Number(button.dataset.ticks), def)));
  }
  input.addEventListener("compositionstart", () => {
    composing = true;
    saveButton.disabled = true;
  });
  input.addEventListener("compositionend", () => {
    composing = false;
    dirty = true;
    paintInput();
  });
  input.addEventListener("input", () => {
    dirty = true;
    if (!composing) paintInput();
  });
  function saveInput() {
    if (saving || composing) return;
    const direct = directValue();
    if (!direct) return invalid();
    void save(direct.value);
  }
  input.addEventListener("keydown", event => {
    if (event.key !== "Enter" || event.isComposing || event.keyCode === 229 || composing) return;
    event.preventDefault();
    saveInput();
  });
  saveButton.addEventListener("click", saveInput);

  paint(stored);
  return { root, sync(value) {
    stored = Number(displayRaw(def, value));
    if (!drag) paint(stored);
  } };
}
