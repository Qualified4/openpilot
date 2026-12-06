import { collectSettingSearchMatches } from "../settings/search/entries.js";
import { normalizeSettingSearchQuery } from "../settings/search/match.js";

export function canSubmitSearch(composing, event) {
  return !composing && !event.isComposing && event.keyCode !== 229;
}

export function createGlobalSearch({ settings, values, records, device, select, text }) {
  const panel = document.getElementById("hybridSearchPanel");
  const triggers = document.querySelectorAll(".nordic-search-trigger");
  const input = document.getElementById("hybridSearchInput");
  const reset = document.getElementById("hybridSearchReset");
  const backdrop = document.getElementById("hybridSearchBackdrop");
  const status = document.getElementById("hybridSearchStatus");
  const results = document.getElementById("hybridSearchResults");
  const more = document.getElementById("hybridSearchMore");
  const filters = document.getElementById("hybridSearchFilters");
  const background = document.querySelectorAll("#swipeContainer, nav.topbar");
  let kind = "all";
  let controller;
  let offset = 0;
  let hasMore = true;
  let savedRecords = [];
  let composing = false;
  let blockedSubmit = false;
  let closePending = false;
  let selecting = false;
  let restoreScroll;
  let activeTrigger;

  function hide() {
    if (panel.hidden) return;
    controller?.abort();
    panel.hidden = true;
    if (backdrop) backdrop.hidden = true;
    for (const element of background) element.inert = false;
    globalThis.syncModalBodyLock?.();
    if (!selecting) restoreScroll?.();
    restoreScroll = undefined;
    activeTrigger.setAttribute("aria-expanded", "false");
    activeTrigger = undefined;
  }

  function close() {
    if (panel.hidden || closePending || selecting) return;
    closePending = true;
    hide();
    if (history.state?.globalSearch) history.back();
    else closePending = false;
  }

  function onPop(state) {
    if (closePending) {
      closePending = false;
      return true;
    }
    if (state?.globalSearch) {
      const next = { ...state };
      delete next.globalSearch;
      history.replaceState(next, "");
      return false;
    }
    if (!panel.hidden) {
      hide();
      return true;
    }
    return false;
  }

  function row(title, clue, target) {
    const button = document.createElement("button");
    button.type = "button";
    button.className = "btn hybrid-search-result";
    const label = document.createElement("strong");
    label.textContent = title;
    const description = document.createElement("span");
    description.textContent = clue || text("hybrid_unknown", "Unavailable");
    const type = document.createElement("small");
    type.textContent = text({ setting: "nordic_nav_settings", logs: "nordic_nav_logs", tools: "nordic_device" }[target.kind],
      { setting: "Driving settings", logs: "Driving records", tools: "Device" }[target.kind]);
    type.className = "hybrid-result-kind";
    button.append(label, type, description);
    button.onclick = async () => {
      if (selecting || closePending) return;
      selecting = true;
      hide();
      try {
        await select(target);
      } catch (error) {
        showAppToast(error.message || text("failed", "Failed"), { tone: "error" });
      } finally {
        if (history.state?.globalSearch) {
          const state = { ...history.state };
          delete state.globalSearch;
          history.replaceState(state, "");
        }
        selecting = false;
      }
    };
    return button;
  }

  async function render({ nextPage = false } = {}) {
    controller?.abort();
    controller = new AbortController();
    const { signal } = controller;
    const query = normalizeSettingSearchQuery(input.value);
    if (reset) reset.hidden = !query && kind === "all";
    const match = (value) => query.split(/\s+/u).every(term => normalizeSettingSearchQuery(value).includes(term));
    if (!nextPage) {
      offset = 0;
      savedRecords = [];
      hasMore = true;
    }
    results.replaceChildren();
    more.hidden = true;
    status.textContent = text("loading", "Loading…");

    const wantsSettings = kind === "all" || kind === "setting";
    const wantsRecords = kind === "logs" || (kind === "all" && query);
    const wantsDevice = kind === "all" || kind === "tools";
    const datasets = await Promise.allSettled([
      wantsSettings && query ? settings() : [],
      wantsRecords && hasMore ? records(offset, signal) : null,
      wantsDevice ? device() : [],
    ]);
    if (signal.aborted) return;
    const [settingRows, page, deviceRows] = datasets;
    if (page.value) {
      savedRecords = [...new Map([...savedRecords, ...page.value.routes].map(entry => [entry.route, entry])).values()];
      hasMore = Boolean(page.value.hasMore && page.value.nextOffset > offset);
      offset = page.value.nextOffset;
    }

    const settingMatches = collectSettingSearchMatches(settingRows.value || [], { query, limit: 30 });
    const resultValues = settingMatches.entries.length
      ? await values(settingMatches.entries).catch(() => ({})) : {};
    if (signal.aborted) return;
    for (const entry of settingMatches.entries) {
      results.append(row(entry.title || entry.name, resultValues[entry.name], { kind: "setting", id: entry.name }));
    }
    if (wantsRecords) {
      for (const entry of savedRecords.filter(entry => match(`${entry.title || ""} ${entry.date} ${entry.terms || ""} ${entry.route}`))) {
        results.append(row(entry.title || entry.date || entry.route,
          [entry.date, entry.pending].filter(Boolean).join(" · "), { kind: "logs", id: entry.route, entry: entry.entry }));
      }
    }
    for (const item of (deviceRows.value || []).filter(item => match(`${item.title} ${item.terms || ""}`))) {
      results.append(row(item.title, item.clue, { kind: "tools", id: item.id }));
    }
    more.hidden = !wantsRecords || (!hasMore && page.status !== "rejected");
    status.textContent = datasets.some(source => source.status === "rejected")
      ? text("hybrid_partial_error", "Some results could not be loaded.")
      : !query && kind === "all" ? text("hybrid_search_start", "Enter a setting, drive date or device action.")
        : results.childElementCount ? ""
        : wantsRecords && hasMore ? text("hybrid_partial", "No matches on the loaded pages.")
          : text("hybrid_no_results", "No matching results.");
  }

  function open(event) {
    if (!panel.hidden || closePending || selecting) return;
    composing = blockedSubmit = false;
    if (!history.state?.page) history.replaceState({ ...history.state, page: typeof CURRENT_PAGE !== "undefined" ? CURRENT_PAGE : "home" }, "");
    history.pushState({ ...history.state, globalSearch: true }, "");
    const scroller = document.querySelector?.("#swipeContainer > .page:not([hidden])")?.querySelector(
      ".tools-scroll-stack, .nordic-home-body, .logs-content, #settingScreenGroups"
    );
    const previous = [scroller, document.scrollingElement].filter(Boolean).map(element => [element, element.scrollTop, element.scrollLeft]);
    restoreScroll = () => {
      for (const [element, top, left] of previous) element.scrollTo({ top, left });
    };
    for (const element of background) element.inert = true;
    panel.hidden = false;
    if (backdrop) backdrop.hidden = false;
    globalThis.syncModalBodyLock?.();
    activeTrigger = event.currentTarget;
    activeTrigger.setAttribute("aria-expanded", "true");
    input.focus();
    void render();
  }
  for (const trigger of triggers) trigger.addEventListener("click", open);
  document.getElementById("hybridSearchClose").onclick = close;
  if (backdrop) backdrop.onclick = close;
  if (reset) reset.onclick = () => {
    input.value = "";
    kind = "all";
    for (const button of filters.children) button.setAttribute("aria-pressed", String(button.dataset.searchKind === kind));
    void render();
  };
  more.onclick = () => void render({ nextPage: true });
  filters.onclick = event => {
    const filter = event.target.closest("[data-search-kind]");
    if (!filter) return;
    kind = filter.dataset.searchKind;
    for (const button of filters.children) button.setAttribute("aria-pressed", String(button === filter));
    void render();
  };
  input.addEventListener("compositionstart", () => { composing = true; });
  input.addEventListener("compositionend", () => {
    composing = false;
    void render();
  });
  input.addEventListener("input", event => {
    if (canSubmitSearch(composing, event)) void render();
  });
  panel.addEventListener("keydown", event => {
    const isEnter = event.key === "Enter" || event.keyCode === 229;
    if (isEnter && !canSubmitSearch(composing, event)) {
      blockedSubmit = true;
      event.preventDefault();
    }
  });
  panel.addEventListener("keyup", () => { blockedSubmit = false; });
  document.getElementById("hybridSearchForm").addEventListener("submit", event => {
    event.preventDefault();
    if (!blockedSubmit && canSubmitSearch(composing, event)) results.querySelector("button")?.click();
  });
  return { onPop };
}
