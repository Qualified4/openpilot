"use strict";

(() => {
  const key = "carrot_web_theme";
  const system = matchMedia("(prefers-color-scheme: light)");
  const root = document.documentElement;
  function apply(mode) {
    if (mode !== "light" && mode !== "dark") mode = "auto";
    const theme = mode === "auto" ? (system.matches ? "light" : "dark") : mode;
    root.dataset.themeMode = mode;
    root.dataset.theme = theme;
    const scheme = mode === "auto" ? "dark light" : mode === "light" ? "only light" : "dark";
    for (const meta of document.querySelectorAll('meta[name="color-scheme"], meta[name="supported-color-schemes"]')) {
      meta.content = scheme;
    }
    for (const meta of document.querySelectorAll('meta[name="theme-color"]')) {
      const light = mode === "auto" ? meta.media.includes("light") : theme === "light";
      meta.content = light ? "#F1EFE9" : "#141413";
    }
    const choice = document.querySelector(`#nordicThemeMode input[value="${mode}"]`);
    if (choice) choice.checked = true;
    window.dispatchEvent(new Event("carrot:themechange"));
  }
  let saved;
  try { saved = localStorage.getItem(key); } catch {}
  apply(saved);
  system.addEventListener("change", () => { if (root.dataset.themeMode === "auto") apply("auto"); });
  window.addEventListener("storage", event => { if (event.key === key || event.key === null) apply(event.newValue); });
  window.setNordicThemeMode = mode => {
    try { localStorage.setItem(key, mode); } catch {}
    apply(mode);
  };
})();
