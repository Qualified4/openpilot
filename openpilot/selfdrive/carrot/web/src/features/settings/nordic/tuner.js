import { directRulerValue, displayRaw, nordicDefault, rulerBounds, snapRulerValue, stepRulerValue } from "./display.js";

function topCar(x, y, angle = 0, opacity = 1) {
  return `<image href="/assets/sonata-top.webp" x="-26" y="-14" width="52" height="28"
    transform="translate(${x} ${y}) rotate(${angle})" opacity="${opacity}"/>`;
}

// Two cars in profile. Ranges up to 10 m draw the gap to the scale of the
// 4.9 m own car; longer ones only show how far along the range the value is.
function gapSvg(model, value, fraction, amber, caption) {
  const metre = 150 / 4.9;
  const metres = value / model.scale;
  const toScale = model.gapToScale;
  const gap = toScale ? metres * metre : 44 + fraction * 260;
  const left = 320 - gap / 2;
  const right = 320 + gap / 2;
  const ground = 130;
  const car = (name, x, width, height) => {
    const image = y => `<image href="/assets/${name}.webp" x="${x}" y="${y}" width="${width}" height="${height}"`;
    const below = 2.8;
    return `${image(ground + below - height)}/><g opacity=".12">${image(below - ground - height)} transform="scale(1 -1)"/></g>`;
  };
  const lamp = `cx="${right + 5}" cy="${ground - 26}" fill="#ff4a3a"`;
  const ticks = toScale ? Array.from({ length: Math.ceil(metres) - 1 }, (_, i) => `M${left + (i + 1) * metre} ${ground + 4}v8`).join("") : "";
  const label = Math.max(64, caption.length * 10 + 20);
  return `<svg viewBox="0 18 640 164" role="img" aria-label="${caption}">
    <path d="M-400 ${ground}H1040" stroke="var(--nordic-groove)"/>
    ${car("sonata-side", left - 150, 150, 50)}${car("lead-suv-side", right, 142.4, 52.2)}
    <circle ${lamp} r="13" opacity=".16"/><circle ${lamp} r="6" opacity=".4"/>
    <rect x="${left}" y="${ground - 62}" width="${gap}" height="62" fill="${amber}" opacity=".14"/>
    <path d="M${left} ${ground - 62}V${ground + 12}M${right} ${ground - 62}V${ground + 12}" stroke="${amber}" stroke-width="1.5" stroke-dasharray="3 3"/>
    <path d="M${left} ${ground + 12}H${right}${ticks}" stroke="${amber}" stroke-width="2" fill="none"/>
    <g class="nordic-road__label"><rect x="${320 - label / 2}" y="${ground + 14}" width="${label}" height="26" rx="6" fill="var(--nordic-surface)" stroke="var(--nordic-key-line)"/>
    <text x="320" y="${ground + 32}" text-anchor="middle" class="nordic-road__value">${caption}</text></g>
  </svg>`;
}

// Each diagram is relative to the setting's range, independent of live sensors.
function roadSvg(model, value, fraction, text, escape) {
  const amber = "var(--nordic-mark, var(--nordic-accent))";
  const road = "var(--nordic-raised)";
  const line = "var(--nordic-road-line)";
  const caption = escape(model.label(value));
  let body;
  if (model.viz === "gap") return gapSvg(model, value, fraction, amber, caption);
  // Cars, path and labels stay inside the 320 x 100 view box. Only the road runs
  // past its sides, so a wider card shows more road and never crops a car.
  if (model.viz === "camera") {
    // The camera stands still. The line where slowing ends moves away from it,
    // so the band between them is the margin this setting controls.
    const camera = 276;
    const done = camera - 24 - fraction * 166;
    body = `<rect x="-400" width="1120" height="64" fill="${road}"/>
      <path d="M-400 8H720M-400 56H720" stroke="${line}" stroke-width="2" stroke-dasharray="14 12"/>
      ${topCar(46, 32)}
      <rect x="${done}" y="9" width="${camera - done}" height="46" fill="${amber}" opacity=".16"/>
      <path d="M${done} 9V75" stroke="${amber}" stroke-width="2" stroke-dasharray="4 4"/>
      <path d="M${camera} 3V75" stroke="var(--nordic-text)" stroke-width="2.5"/>
      <circle cx="297" cy="32" r="14" fill="var(--nordic-surface)" stroke="var(--nordic-text)" stroke-width="2"/>
      <path d="M289 28.5h3l1.8-2.5h6.4l1.8 2.5h3v10h-16z" fill="var(--nordic-text)"/>
      <circle cx="297" cy="33" r="3.2" fill="${amber}" stroke="var(--nordic-surface)" stroke-width="1.4"/>
      <path d="M${done + 2} 75H${camera - 2}M${done + 6} 71l-4 4 4 4M${camera - 6} 71l4 4-4 4" stroke="${amber}" stroke-width="2" stroke-linecap="round" stroke-linejoin="round" fill="none"/>
      <text x="${(done + camera) / 2}" y="95" text-anchor="middle" class="nordic-road__value">${caption}</text>`;
  } else if (model.viz === "lane") {
    const y = x => 50 + 16 * Math.exp(-fraction * 9 * (x - 42) / 260);
    const path = Array.from({ length: 25 }, (_, i) => `${i ? "L" : "M"}${42 + 10 * i} ${y(42 + 10 * i).toFixed(1)}`).join("");
    body = `<rect x="-400" width="1120" height="100" fill="${road}"/>
      <path d="M-400 9H720M-400 91H720" stroke="${line}" stroke-width="2"/>
      <path d="M-400 50H720" stroke="${line}" stroke-dasharray="3 9"/>
      <path d="${path}" fill="none" stroke="${amber}" stroke-width="3" stroke-linecap="round"/>
      ${topCar(48, y(48), -fraction * 21)}${topCar(282, y(282), 0, .35)}`;
  } else {
    const depth = model.viz === "early" ? (0.35 - fraction) * 30 : fraction * 19;
    const track = "M-400 72H70C160 72 232 64 300 36L980 -244";
    const path = `M50 72H70C160 72 232 ${64 + depth} 300 36`;
    body = `<path d="${track}" stroke="${line}" stroke-width="42" fill="none"/>
      <path d="${track}" stroke="${road}" stroke-width="38" fill="none"/>
      <path d="${track}" stroke="${line}" stroke-dasharray="3 9" fill="none"/>
      <path d="${path}" stroke="${amber}" stroke-width="3" stroke-linecap="round" ${model.viz === "speed" ? `stroke-dasharray="3 ${5 + fraction * 13}"` : ""} fill="none"/>
      <circle cx="300" cy="36" r="4" fill="${amber}"/>
      ${topCar(50, 72)}`;
  }
  return `<svg viewBox="0 0 320 100" role="img" aria-label="${escape(text("nordic_preview", "Illustrative setting preview"))}">${body}</svg>`;
}

export function createNordicTuner({ document, def, model, title, text, escape, initial, commit, invalid }) {
  const { min, max, step } = rulerBounds(def);
  const trackSize = (max - min) / step;
  const tickWidth = 10;
  const tickCount = Math.min(1000, trackSize);
  const rulerScale = tickCount / trackSize;
  const rawDefault = Number(nordicDefault(def));
  const clampedDefault = Math.max(min, Math.min(max, rawDefault));
  model = { ...model, gapToScale: max / model.scale <= 10 };
  const step1 = direction => escape(text("nordic_ticks", "{steps} steps", { steps: direction + "1" }));
  const root = document.createElement("section");
  root.className = "nordic-tuner";
  root.innerHTML = `
    ${model.viz ? `<div class="nordic-road nordic-road--${model.viz === "gap" ? "gap" : "top"}"></div>` : ""}
    <div class="nordic-ruler" role="slider" tabindex="0" aria-label="${escape(title)}">
      <div class="nordic-ticks" aria-hidden="true"><i></i></div><span class="nordic-needle" aria-hidden="true"></span>
    </div>
    <div class="nordic-ends">
      <span>${escape(model.lower || model.label(min))}</span>
      <span>${escape(model.upper || model.label(max))}</span>
    </div>
    <div class="nordic-adjust">
      <button type="button" class="btn studio-key" data-ticks="-1" aria-label="${step1("−")}">−</button>
      <div class="nordic-lcd">
        <button type="button" class="nordic-number"><strong></strong><small></small></button>
        <label class="nordic-entry-field" aria-label="${escape(text("hybrid_direct", "Enter a number"))}">
          <input inputmode="${min < 0 ? "text" : "decimal"}" enterkeyhint="done" autocomplete="off"><small>${escape(model.suffix || "")}</small>
        </label>
      </div>
      <button type="button" class="btn studio-key" data-ticks="1" aria-label="${step1("+")}">+</button>
    </div>
    <div class="nordic-tuner__foot">
      <p class="nordic-compare"></p>
      <p data-input-status role="status"></p>
      <button type="button" class="btn studio-reset" data-reset>${escape(text("studio_reset", "Default"))}</button>
      <button type="button" class="btn hybrid-primary" data-save>${escape(text("save", "Save"))}</button>
    </div>
  `;
  const number = root.querySelector(".nordic-number");
  const valueText = number.querySelector("strong");
  const unitText = number.querySelector("small");
  const compare = root.querySelector(".nordic-compare");
  const input = root.querySelector(".nordic-entry-field input");
  const saveButton = root.querySelector("[data-save]");
  const resetButton = root.querySelector("[data-reset]");
  const inputStatus = root.querySelector("[data-input-status]");
  const ruler = root.querySelector(".nordic-ruler");
  const strip = root.querySelector(".nordic-ticks");
  const visual = root.querySelector(".nordic-road");
  const buttons = [...root.querySelectorAll("[data-ticks]")];
  const position = value => (Math.max(min, Math.min(max, value)) - min) / step * rulerScale * tickWidth;
  strip.style.width = `${tickCount * tickWidth + 1}px`;
  strip.querySelector("i").style.left = `${position(clampedDefault)}px`;
  const labels = [];
  const labelEvery = tickCount > 60 ? 10 : 5;
  for (let tick = 0; tick <= tickCount; tick += labelEvery) {
    const raw = min + tick * step / rulerScale;
    if (raw > 0 && raw < def.nonzero_min) continue;
    const label = document.createElement("span");
    label.style.left = `${tick * tickWidth}px`;
    const shown = model.entryText(snapRulerValue(raw, def));
    label.textContent = Number.isFinite(Number(shown)) ? String(Number(shown)) : shown;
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
  let editing = false;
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

  function edit(on) {
    editing = on;
    if (!on) dirty = false;
    root.classList.toggle("is-editing", on);
    paintInput();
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
    number.classList.toggle("is-text", !showUnit && !Number.isFinite(Number(label)));
    number.setAttribute("aria-label", label + " · " + text("hybrid_direct", "Enter a number"));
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
    resetButton.disabled = saving || stored === clampedDefault;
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
        edit(false);
      }
    } finally {
      saving = false;
      paint(stored);
    }
  }

  ruler.addEventListener("keydown", event => {
    if (event.key !== "ArrowLeft" && event.key !== "ArrowRight") return;
    event.preventDefault();
    void save(stepRulerValue(stored, event.key === "ArrowLeft" ? -1 : 1, def));
  });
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
  resetButton.addEventListener("click", () => void save(clampedDefault));
  number.addEventListener("click", () => {
    if (saving) return;
    edit(true);
    input.focus();
    input.select();
  });
  input.addEventListener("blur", () => { if (editing && !dirty) edit(false); });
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
    if (direct.value === stored) return edit(false);
    void save(direct.value);
  }
  input.addEventListener("keydown", event => {
    if (event.key === "Escape") {
      event.preventDefault();
      edit(false);
      return;
    }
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
