"use strict";

import { prioritize, settingSection } from "../features/settings/nordic/priority.js";
import { mountDeviceSummary } from "./fold_device.js";
import { createGlobalSearch } from "../features/search/global.js";

function expandNordicAdvanced(group) {
  if (settingAdvancedOpen || getSettingDerivedModel().getGroupMeta(group)?.category !== "ADVANCED") return;
  settingAdvancedOpen = true;
  renderGroups({ animateGroups: false });
}

function revealNordicSetting(group, target) {
  const rows = document.querySelectorAll("#nordicMaster [data-nordic-setting]");
  if (!Array.from(rows).some(row => row.dataset.nordicSetting === target)) {
    section = settingSection(group, target);
  }
}

async function openNordicSetting(name, { replaceHistory = false } = {}) {
  showPage("setting", !replaceHistory);
  await loadSettings();
  if (!isCarrotSettingTabActive()) await switchSettingTab("carrot");
  const entry = rebuildSettingSearchEntries().find(item => item.name === name && item.source !== "profile");
  if (!entry || CURRENT_PAGE !== "setting") return;
  expandNordicAdvanced(entry.group);
  const group = entry.searchOnly ? SETTING_INLINE_SEARCH_GROUP : entry.group;
  const target = entry.detailParent || name;
  if (!entry.searchOnly) revealNordicSetting(group, target);
  if (entry.searchOnly) await applySettingInlineSearch(entry.name, { pushHistory: !replaceHistory });
  else await activateSettingGroup(group, !replaceHistory, { animateItems: false });
  await selectSettingDetail(group, target, !replaceHistory);
  if (replaceHistory) history.replaceState({
    page: "setting", screen: "detail", group, settingName: target,
    ...(entry.searchOnly ? { inlineSearchQuery: entry.name } : {}),
  }, "");
  if (target !== name) focusSettingItem(name);
}

async function confirmNordicSwitch(item, group, next) {
  if (item.name === "DriverMonitoringMode" && next === 1) return true;
  if (group !== "PROTECTED" && item.risk !== "high") return true;
  return appConfirm(getUIText("setting_protection_notice"), {
    title: settingItemTitle(item, item.name), confirmDanger: true,
  });
}

function gapStepper(button, item, group) {
  const row = document.createElement("div");
  row.className = "fold-step-row";
  const output = document.createElement("output");
  const buttons = [-1, 1].map(direction => {
    const step = document.createElement("button");
    step.type = "button";
    step.disabled = true;
    step.textContent = direction < 0 ? "−" : "+";
    step.setAttribute("aria-label", settingItemTitle(item, item.name) + " " + step.textContent);
    step.onclick = async () => {
      const previous = Number(output.value);
      const next = previous + direction * item.unit;
      if (next < item.min || next > item.max) return;
      buttons.forEach(control => { control.disabled = true; });
      try {
        const receipt = await writeParam(item.name, next);
        cacheSettingValue(item.name, receipt.value, group);
        applyRestoredSettingValuesToRenderedItems({ [item.name]: receipt.value }, { animate: false });
      } catch (error) {
        paintNordicRow(button, previous);
        reportNordicError(error);
      }
    };
    return step;
  });
  row.append(button, buttons[0], output, buttons[1]);
  return row;
}

const rowIcons = {
  MyDrivingMode: "speed", LanelessCentering: "road", LaneChangeDelay: "clock", RecordRoadCam: "video",
  AutoNaviSpeedCtrlMode: "video", AutoNaviSpeedCtrlEnd: "video", CanfdBvmReverse: "video",
};
let section;
let inlineDistance;
const categoryBar = document.getElementById("foldCategories");
const moreCategories = document.getElementById("foldMore");
const distanceCard = document.getElementById("foldDistance");
const options = document.querySelector(".fold-options");
const searchSlot = document.getElementById("nordicSearchSlot");
document.getElementById("foldFind").onclick = () => {
  searchSlot.hidden = !searchSlot.hidden && !settingInlineSearchQuery;
  if (!searchSlot.hidden) document.getElementById("settingInlineSearchInput").focus();
};
document.getElementById("foldMenu").onclick = event => {
  options.hidden = !options.hidden;
  searchSlot.hidden = options.hidden && !settingInlineSearchQuery;
  event.currentTarget.setAttribute("aria-expanded", String(!options.hidden));
};
document.getElementById("foldProfiles").onclick = () => {
  const first = document.querySelector("#groupList .setting-profile-divider:not(.setting-category-divider)");
  (first || document.getElementById("btnSettingFabProfileAdd")).scrollIntoView({ block: "start" });
};
document.getElementById("foldHistory").onclick = async () => {
  try {
    await refreshNordicRecent();
    const strip = document.getElementById("nordicRecent");
    if (strip.hidden) showAppToast(getUIText("setting_history_empty"));
    else strip.scrollIntoView({ block: "nearest" });
  } catch (error) { reportNordicError(error); }
};

function firstSetting() {
  return document.querySelector("#nordicMaster [data-nordic-setting]");
}
function showFirstDetail() {
  if (!isSettingSplitMode() || CURRENT_PAGE !== "setting" || !isCarrotSettingTabActive() || settingInlineSearchQuery) return;
  const row = firstSetting();
  if (row) selectSettingDetail(row.dataset.groupId, row.dataset.nordicSetting, false).catch(reportNordicError);
}
function changeCategory(next) {
  section = next;
  moreCategories.hidden = true;
  if (settingInlineSearchQuery) exitSettingInlineSearchSurface();
  renderNordicMaster();
  document.getElementById("settingScreenGroups").scrollTop = 0;
  showFirstDetail();
}
document.getElementById("foldHardware").onclick = () => changeCategory("hardware");

function renderCategories() {
  categoryBar.replaceChildren();
  moreCategories.replaceChildren();
  const labels = {
    favorites: getSettingFavoritesLabel(), gap: getSettingGroupLabel("FOCUS_GAP"),
    steer: getSettingGroupLabel("FOCUS_STEER"), lane: getUIText("fold_lane"),
    speed: getUIText("fold_speed"), hardware: getUIText("fold_hardware"),
    device: getSettingGroupLabel("FOCUS_DEVICE"), general: getSettingGroupLabel("GENERAL_START_AUTO"),
    all: getUIText("fold_all"),
  };
  const main = ["favorites", "gap", "steer"];
  for (const [id, label] of Object.entries(labels)) {
    const button = document.createElement("button");
    button.type = "button";
    button.textContent = label;
    button.dataset.category = id;
    button.setAttribute("aria-pressed", String(id === section));
    button.onclick = () => changeCategory(id);
    (main.includes(id) ? categoryBar : moreCategories).appendChild(button);
  }
  const more = document.createElement("button");
  more.type = "button";
  more.textContent = main.includes(section) ? labels.all : labels[section];
  more.setAttribute("aria-pressed", String(!main.includes(section)));
  more.setAttribute("aria-expanded", String(!moreCategories.hidden));
  more.onclick = () => {
    moreCategories.hidden = !moreCategories.hidden;
    more.setAttribute("aria-expanded", String(!moreCategories.hidden));
  };
  categoryBar.appendChild(more);
}

function mountDistance(item, group, raw) {
  const title = settingItemTitle(item, item.name);
  const model = window.CarrotNordicSettings.displaySetting(item, LANG);
  const tuner = window.CarrotNordicSettings.createTuner({
    document, def: item, model, title, text: getUIText, escape: escapeHtml, initial: raw,
    async commit(value) {
      try {
        const receipt = await writeParam(item.name, value);
        cacheSettingValue(item.name, receipt.value, group);
        applyRestoredSettingValuesToRenderedItems({ [item.name]: receipt.value }, { animate: false });
        return receipt.value;
      } catch (error) {
        reportNordicError(error);
        return readStoredParam(item.name);
      }
    },
    invalid: () => showAppToast(getUIText("setting_value_invalid")),
  });
  const head = document.createElement("header");
  head.innerHTML = '<button type="button"></button><button type="button" class="nordic-favorite"></button>';
  head.firstChild.textContent = title;
  head.firstChild.onclick = () => selectSettingDetail(group, item.name, true, { nordicList: true }).catch(reportNordicError);
  head.lastChild.setAttribute("aria-label", getSettingFavoritesLabel());
  head.lastChild.onclick = () => toggleSettingFavorite(item.name);
  syncSettingFavoriteButton(head.lastChild, item.name);
  inlineDistance = tuner;
  distanceCard.replaceChildren(head, tuner.root);
  distanceCard.hidden = false;
}

function renderNordicMaster() {
  const root = document.getElementById("nordicMaster");
  const groups = getSettingGroupsForDisplay().filter(group => !group.virtual);
  if (!groups.length) return;
  const favorites = getSettingItemEntriesForGroup(SETTING_FAVORITES_GROUP).map(({ item }) => item.name);
  section ??= favorites.length ? "favorites" : "gap";
  const all = groups.flatMap(meta => getSettingItemEntriesForGroup(meta.group).map(({ item }) => ({
    item, group: meta, section: settingSection(meta.group, item.name),
  })));
  const listed = prioritize(all.filter(row => section === "all" || (section === "favorites"
    ? favorites.includes(row.item.name) : row.section === section)), section);
  const headingOf = ({ item, group, section: itemSection }) =>
    section === "all" ? getSettingGroupLabel(group.group)
      : window.CarrotNordicSettings.subgroupLabel(item.name, LANG)
        || (itemSection === "lane" ? getUIText("fold_lane") : getSettingGroupLabel(group.group));
  // Favorites lead every list and are not repeated further down. The rest keep
  // their order, gathered under the first appearance of each heading.
  const sets = new Map([[getSettingFavoritesLabel(), listed.filter(row => favorites.includes(row.item.name))]]);
  if (section !== "favorites") {
    for (const row of listed) {
      if (favorites.includes(row.item.name)) continue;
      const heading = headingOf(row);
      if (!sets.has(heading)) sets.set(heading, []);
      sets.get(heading).push(row);
    }
  }
  const rows = [...sets].flatMap(([heading, entries]) => entries.map(row => ({ ...row, heading })));
  const signature = JSON.stringify([LANG, section, favorites, rows.map(row => row.item.name)]);
  if (root.dataset.signature !== signature) {
    root.dataset.signature = signature;
    root.hidden = false;
    root.replaceChildren();
    distanceCard.hidden = true;
    inlineDistance = null;
    renderCategories();
    const names = new Set();
    if (!rows.length) {
      const empty = document.createElement("p");
      empty.textContent = getUIText("setting_favorites_empty_desc", getUIText("setting_favorites_empty_title"));
      root.appendChild(empty);
    }
    let previousHeading;
    let warned = false;
    for (const { item, group, section: itemSection, heading } of rows) {
      if (previousHeading !== heading) {
        const title = document.createElement("h3");
        title.textContent = heading;
        root.appendChild(title);
        previousHeading = heading;
      }
      const button = document.createElement("button");
      button.type = "button";
      button.dataset.nordicSetting = item.name;
      button.dataset.groupId = group.group;
      const icon = document.createElement("i");
      icon.className = "nordic-row-icon";
      icon.dataset.icon = rowIcons[item.name] || itemSection;
      icon.setAttribute("aria-hidden", "true");
      const label = document.createElement("span");
      label.textContent = settingItemTitle(item, item.name);
      const protectedGroup = group.category === "PROTECTED";
      if (protectedGroup && section !== "favorites" && !warned) {
        warned = true;
        const notice = document.createElement("div");
        notice.className = "fold-protection";
        notice.textContent = getUIText("setting_protection_notice");
        root.appendChild(notice);
      }
      const badge = carrotSettingsRuntime.risk.renderBadge(
        protectedGroup && !item.risk ? { ...item, risk: "high" } : item,
        { escape: escapeHtml, text: getUIText }
      );
      if (badge) {
        label.insertAdjacentHTML("beforeend", badge);
        const badgeId = `nordic-risk-${item.name}`;
        label.lastElementChild.id = badgeId;
        button.setAttribute("aria-describedby", badgeId);
      }
      const value = document.createElement("strong");
      if (item.name === "UseWideCamera") {
        const note = document.createElement("small");
        note.className = "fold-reboot";
        note.textContent = getUIText("fold_reboot");
        label.appendChild(note);
      }
      button.append(icon, label);
      button.onclick = () => {
        const scroll = document.getElementById("settingScreenGroups");
        history.replaceState({ ...history.state, nordicScroll: scroll?.scrollTop || 0 }, "");
        selectSettingDetail(group.group, item.name, true, { nordicList: true }).catch(reportNordicError);
      };
      if (getSettingControlConfig(item).kind === "toggle") {
        // Selecting a setting for inspection must never change its value.
        const row = document.createElement("div");
        row.className = "fold-switch-row";
        const toggle = document.createElement("button");
        toggle.type = "button";
        toggle.setAttribute("role", "switch");
        toggle.setAttribute("aria-label", settingItemTitle(item, item.name));
        if (badge) toggle.setAttribute("aria-describedby", button.getAttribute("aria-describedby"));
        toggle.disabled = true;
        toggle.append(value);
        const status = document.createElement("small");
        status.className = "hybrid-switch-status";
        status.setAttribute("aria-live", "polite");
        label.appendChild(status);
        toggle.onclick = async () => {
          if (toggle.disabled) return;
          const next = toggle.getAttribute("aria-checked") === "true" ? 0 : 1;
          toggle.dataset.saving = "true";
          toggle.disabled = true;
          let failed = false;
          try {
            if (!await confirmNordicSwitch(item, group.category, next)) return;
            status.textContent = getUIText("hybrid_saving", "Saving…");
            const receipt = await writeParam(item.name, next);
            cacheSettingValue(item.name, receipt.value, group.group);
            applyRestoredSettingValuesToRenderedItems({ [item.name]: receipt.value }, { animate: false });
          } catch (error) {
            failed = true;
            reportNordicError(error);
          } finally {
            delete toggle.dataset.saving;
            toggle.disabled = toggle.dataset.hasValue !== "true";
            toggle.toggleAttribute("data-failed", failed);
            status.textContent = failed ? getUIText("hybrid_save_failed", "Save failed · Try again")
              : getUIText("hybrid_immediate", "Saves immediately");
          }
        };
        row.append(button, toggle);
        root.appendChild(row);
      } else {
        value.textContent = "—";
        button.append(value);
        root.appendChild(item.name === "CruiseGapLevels" ? gapStepper(button, item, group.group) : button);
      }
      names.add(item.name);
    }
    if (section === "device" || section === "all") {
      const anchor = document.createElement("div");
      anchor.id = "nordicMapbox";
      root.appendChild(anchor);
    }
    if (names.size) bulkGet([...names]).then(values => {
      if (root.dataset.signature !== signature) return;
      for (const row of root.querySelectorAll("[data-nordic-setting]")) {
        paintNordicRow(row, values[row.dataset.nordicSetting]);
      }
      const distance = section !== "all" && rows.find(row => row.item.name === "StopDistanceCarrot");
      if (distance && values.StopDistanceCarrot != null) {
        mountDistance(distance.item, distance.group.group, values.StopDistanceCarrot);
      }
    }).catch(error => {
      if (root.dataset.signature !== signature) return;
      const retry = document.createElement("button");
      retry.type = "button";
      retry.textContent = getUIText("hybrid_retry_connection");
      retry.onclick = () => { delete root.dataset.signature; renderNordicMaster(); };
      root.prepend(retry);
      reportNordicError(error);
    });
    window.CarrotMapboxTokenSettings?.sync();
  }
  if (settingInlineSearchQuery) searchSlot.hidden = false;
  if (!CURRENT_GROUP && !settingInlineSearchQuery && isSettingSplitMode()) {
    queueMicrotask(() => { if (!CURRENT_GROUP) showFirstDetail(); });
  }
  for (const row of root.querySelectorAll("[data-nordic-setting]")) {
    const selected = row.dataset.nordicSetting === CURRENT_SETTING_DETAIL;
    row.setAttribute("aria-current", String(selected));
  }
}

function paintNordicRow(row, raw) {
  const item = findSettingItemByName(row.dataset.nordicSetting)?.item;
  if (!item) return;
  if (row.parentElement?.classList.contains("fold-step-row")) {
    const [, minus, output, plus] = row.parentElement.children;
    output.value = raw ?? "—";
    minus.disabled = raw == null || Number(raw) <= item.min;
    plus.disabled = raw == null || Number(raw) >= item.max;
  }
  const toggle = row.nextElementSibling;
  if (toggle?.getAttribute("role") === "switch") {
    toggle.removeAttribute("data-failed");
    toggle.setAttribute("aria-checked", String(raw === true || Number(raw) === 1));
    toggle.dataset.hasValue = String(raw != null);
    toggle.disabled = raw == null || toggle.dataset.saving === "true";
    const status = row.querySelector(".hybrid-switch-status");
    if (status && !toggle.dataset.saving) status.textContent = getUIText("hybrid_immediate", "Saves immediately");
  } else {
    if (item.name === "StopDistanceCarrot" && raw != null) inlineDistance?.sync(raw);
    const value = row.lastElementChild;
    value.textContent = raw == null ? "—" : formatSettingDisplayValue(item, raw);
    paintNordicMeter(value, item, Number(raw));
  }
}

// A short bar under the value: how far along the range it is, or which of a
// few choices is picked.
function paintNordicMeter(value, item, raw) {
  const [min, max] = [Number(item.min), Number(item.max)];
  const measured = Number.isFinite(raw) && max > min;
  value.toggleAttribute("data-meter", measured);
  if (!measured) return;
  const at = Math.max(0, Math.min(1, (raw - min) / (max - min)));
  const choices = max - min <= 5 ? max - min + 1 : 0;
  value.style.setProperty("--pips", choices || 1);
  value.style.setProperty("--from", choices ? (raw - min) / choices * 100 + "%" : "0%");
  value.style.setProperty("--to", choices ? (raw - min + 1) / choices * 100 + "%" : at * 100 + "%");
}

function reportNordicError(error) {
  showAppToast(error?.message || getUIText("failed", "Failed"), { tone: "error" });
}

const recentStrip = document.getElementById("nordicRecent");
const recentRows = document.getElementById("nordicRecentRows");
const settingGroups = document.getElementById("settingScreenGroups");

function updateChipFades() {
  const { scrollLeft, scrollWidth, clientWidth } = recentRows;
  recentRows.classList.toggle("fade-left", scrollLeft > 0);
  recentRows.classList.toggle("fade-right", scrollWidth - clientWidth - scrollLeft > 0.5);
}

function updateListFade() {
  // The clipping edge moves below the recent settings only when the strip sticks.
  const scrolled = settingGroups.scrollTop > 0;
  const pinned = scrolled && !recentStrip.hidden &&
    recentStrip.getBoundingClientRect().top <= settingGroups.getBoundingClientRect().top + 0.5;
  recentStrip.classList.toggle("fade-below", pinned);
  settingGroups.toggleAttribute("data-fade-top", scrolled && !pinned);
}

recentRows.addEventListener("scroll", updateChipFades, { passive: true });
settingGroups.addEventListener("scroll", updateListFade, { passive: true });
const fadeObserver = new ResizeObserver(() => {
  updateChipFades();
  updateListFade();
});
fadeObserver.observe(recentRows);
fadeObserver.observe(settingGroups);

let nordicHistoryRequest = 0;
async function refreshNordicRecent() {
  const request = ++nordicHistoryRequest;
  if (CURRENT_PAGE !== "setting" || !isCarrotSettingTabActive()) {
    recentStrip.hidden = true;
    return;
  }
  if (!SETTINGS) await loadSettings();
  const payload = await getJson("/api/param_changes?limit=20");
  if (CURRENT_PAGE !== "setting" || !isCarrotSettingTabActive() || request !== nordicHistoryRequest) return;
  const seen = new Set();
  const changes = [];
  for (const change of payload.changes || []) {
    if (seen.has(change.name) || change.prev == null || !findSettingItemByName(change.name)) continue;
    seen.add(change.name);
    changes.push(change);
    if (changes.length >= 6) break;
  }
  const fragment = document.createDocumentFragment();
  for (const change of changes) {
    const entry = findSettingItemByName(change.name);
    const name = settingItemTitle(entry.item, change.name);
    const chip = document.createElement("span");
    const open = document.createElement("button");
    open.type = "button";
    open.textContent = name;
    const value = document.createElement("strong");
    value.textContent = formatSettingDisplayValue(entry.item, change.next);
    open.appendChild(value);
    open.onclick = () => openNordicSetting(change.name).catch(reportNordicError);
    const undo = document.createElement("button");
    undo.type = "button";
    undo.setAttribute("aria-label", `${name} · ${getUIText("setting_history_undo", "Undo")}`);
    undo.onclick = async () => {
      undo.disabled = true;
      try {
        const values = await bulkGet([change.name]);
        if (String(values[change.name]) !== String(change.next)) {
          showAppToast(getUIText("nordic_changed_on_device", "This value changed on the device. Review its history first."));
          await refreshNordicRecent();
          return;
        }
        const previous = Number.isFinite(Number(entry.item.min)) && Number.isFinite(Number(change.prev))
          ? normalizeSettingNumericValue(change.prev, entry.item) : change.prev;
        const receipt = await writeParam(change.name, previous, { source: "undo" });
        cacheSettingValue(change.name, receipt.value, entry.group);
        applyRestoredSettingValuesToRenderedItems({ [change.name]: receipt.value }, { animate: true });
      } catch (error) {
        reportNordicError(error);
      } finally {
        undo.disabled = false;
      }
    };
    chip.append(open, undo);
    fragment.appendChild(chip);
  }
  recentRows.replaceChildren(fragment);
  recentStrip.hidden = !changes.length;
  updateChipFades();
  updateListFade();
}

const nordicQuickKeys = window.CarrotNordicSettings.quickSettings;
let nordicFirstUnsentRoute = null;
let nordicSummaryController;
let nordicHomeTimer;
let nordicHomeRequest = 0;

function nordicText(key, vars) {
  return getUIText(key, "", vars);
}

async function refreshNordicHome({ full = false } = {}) {
  const request = ++nordicHomeRequest;
  const preferences = [...nordicQuickKeys, "IsOnroad", "IsOffroad", "CarSelected3", "CarName", "DeviceType", "GitBranch", "GitCommit"];
  if (full) {
    nordicSummaryController?.abort();
    nordicSummaryController = new AbortController();
    setText("nordicUnsentCount", getUIText("loading", "Loading…"));
  }
  const [snapshot, params, model, git, summary, connection] = await Promise.allSettled([
    window.CarrotSettingsStore.preload(),
    bulkGet(preferences),
    getJson("/api/egpu/model"),
    full ? window.CarrotToolsRuntime.refreshGitPullStatus({ ttlMs: 0 }) : Promise.resolve(window.CarrotToolsRuntime.gitStatus),
    full ? window.CarrotLogsRuntime.dashcam.summarizeUnsent(false, { signal: nordicSummaryController.signal }) : null,
    full ? getJson("/api/road-viewer/status") : null,
  ]);
  if (CURRENT_PAGE !== "home" || request !== nordicHomeRequest) return;

  const values = params.value || {};
  const online = params.status === "fulfilled";
  const on = String(values.IsOnroad).toLowerCase();
  const off = String(values.IsOffroad).toLowerCase();
  const driveStatus = !online ? nordicText("nordic_offline")
    : ["1", "true"].includes(on) ? nordicText("nordic_onroad")
      : ["1", "true"].includes(off) ? nordicText("nordic_offroad") : nordicText("nordic_online");
  const modelStatus = model.value;
  const currentModel = window.CarrotEgpuModel.activeModelName(modelStatus);
  const egpuLabel = modelStatus?.active ? nordicText("nordic_egpu_active")
      : modelStatus ? nordicText(modelStatus.available ? "nordic_egpu_standby" : "nordic_egpu_offline") : "";
  const branch = values.GitBranch || git.value?.branch;
  const fullCommit = typeof values.GitCommit === "string" && values.GitCommit || git.value?.head || "";
  const commit = fullCommit.slice(0, 7);
  const state = document.getElementById("nordicHomeStatus");
  state.dataset.online = String(online);
  const hero = document.getElementById("nordicHero");
  hero.dataset.drive = !online ? "offline" : ["1", "true"].includes(on) ? "onroad" : ["1", "true"].includes(off) ? "offroad" : "online";
  hero.dataset.egpu = modelStatus?.active ? "active" : "off";
  const carName = resolveCurrentCarLabel(values) || "Cavin Pilot";
  const parts = carName.match(/^(.+?)\s+(20\d\d[–-]\d{2,4})$/);
  document.getElementById("nordicCarName").textContent = parts?.[1] || carName;
  if (parts) {
    const year = document.createElement("small");
    year.textContent = " " + parts[2];
    document.getElementById("nordicCarName").appendChild(year);
  }
  const connectionLabel = document.querySelector(".fold-home-header .fold-connection");
  connectionLabel.textContent = [values.DeviceType, getUIText(online ? "fold_connected" : "nordic_offline")].filter(Boolean).join(" ");
  connectionLabel.classList.toggle("online", online);
  window.paintFoldIdentity(values.DeviceType);
  paintDeviceModel(modelStatus);
  setText("foldModelName", currentModel || driveStatus);
  setText("nordicHomeDriveState", driveStatus);
  setText("nordicHomeActiveModel", egpuLabel);
  setText("nordicHomeVersion", [branch, commit].filter(Boolean).join(" · "));

  document.getElementById("nordicCheckUpdate").textContent = getUIText(window.CarrotToolsRuntime.updateView.hasUpdates ? "fold_updates" : "nordic_check_update");
  const catalog = snapshot.value?.settings?.items_by_group || {};
  const definitions = new Map(Object.values(catalog).flat().map(item => [item.name, item]));
  const quick = document.getElementById("nordicQuickSettings");
  if (!quick.children.length) {
    for (const name of nordicQuickKeys) {
      const button = document.createElement("button");
      button.className = "btn nordic-quick-value";
      button.type = "button";
      button.dataset.name = name;
      button.append(document.createElement("span"), document.createElement("strong"));
      button.onclick = () => openNordicSetting(name).catch(reportNordicError);
      quick.appendChild(button);
    }
  }
  for (const button of quick.children) {
    const def = definitions.get(button.dataset.name);
    button.hidden = !def;
    if (!def) continue;
    const model = window.CarrotNordicSettings.displaySetting(def, LANG);
    button.firstChild.textContent = settingItemTitle(def, def.name);
    button.lastChild.textContent = online ? model.label(values[def.name] ?? def.default) : "—";
  }

  if (full) {
    const rvState = connection.value?.state;
    const confirmed = summary.value && rvState === "connected" && summary.value.paired !== false;
    const latest = confirmed ? summary.value.latestRoute : null;
    nordicFirstUnsentRoute = latest?.route || null;
    const unsentCard = document.getElementById("nordicUnsentCount").closest("section");
    unsentCard.dataset.pending = latest ? "yes" : confirmed ? "no" : "unknown";
    setText("nordicHomeRvStatus", roadViewerStatusLabel(rvState));
    document.getElementById("nordicHomeRvAction").hidden = Boolean(confirmed) || !rvState;
    document.getElementById("nordicHomeRvRetry").hidden = Boolean(confirmed) || Boolean(rvState);
    setText("nordicUnsentCount", confirmed
      ? nordicText(summary.value.incomplete ? "nordic_segments_min" : "nordic_segments", { count: summary.value.count })
      : getUIText("hybrid_unknown", "Unavailable"));
    const date = latest?.startEpoch > 0 ? new Date(latest.startEpoch * 1000).toLocaleString(LANG) : latest?.route;
    setText("nordicLatestDrive", latest ? `${date} · ${nordicText("nordic_segments", { count: latest.pendingCount })}`
      : confirmed ? getUIText("hybrid_none_pending", "No unsent drives") : getUIText("hybrid_unknown", "Unavailable"));
    document.getElementById("nordicSendLatest").disabled = !latest;
  }
}

async function checkNordicUpdate(event) {
  const button = event.currentTarget;
  if (button.disabled) return;
  button.disabled = true;
  button.setAttribute("aria-busy", "true");
  button.textContent = nordicText("nordic_update_checking");
  try {
    await window.CarrotToolsRuntime.checkForGitUpdate();
    const view = window.CarrotToolsRuntime.updateView;
    if (button.id === "nordicCheckUpdate" && CURRENT_PAGE === "home") showPage("tools", true);
    if (CURRENT_PAGE === "tools") {
      document.getElementById(view.rebooting || view.ready ? "btnUpdateReboot" : view.hasUpdates ? "btnGitPull" : "nordicDeviceUpdate")
        ?.scrollIntoView({ block: "nearest" });
    }
  } finally {
    button.textContent = nordicText(button.id === "nordicCheckUpdate" && window.CarrotToolsRuntime.updateView.hasUpdates ? "fold_updates" : "nordic_check_update");
    button.removeAttribute("aria-busy");
    button.disabled = false;
  }
}

document.getElementById("nordicHomeRvAction").onclick = () => window.CarrotToolsRuntime.openRoadViewerSettings();
document.getElementById("nordicHomeRvRetry").onclick = () => refreshNordicHome({ full: true }).catch(reportNordicError);

document.getElementById("nordicHomeLogs").onclick = () => {
  showPage("logs", true);
  window.CarrotLogsRuntime.activateTab("dashcam");
  document.getElementById("nordicPending")?.scrollIntoView({ block: "nearest" });
};
document.getElementById("nordicSendLatest").onclick = () => {
  if (!nordicFirstUnsentRoute) return;
  showPage("logs", true);
  window.CarrotLogsRuntime.activateTab("dashcam");
  window.CarrotLogsRuntime.dashcam.uploadUnsent(nordicFirstUnsentRoute);
};
const paintDeviceModel = mountDeviceSummary(reportNordicError);
document.getElementById("nordicHomeReboot").onclick = () => {
  showPage("tools", true);
  const target = window.CarrotToolsRuntime.updateView.ready ? "btnUpdateReboot" : "btnReboot";
  document.getElementById(target).scrollIntoView({ block: "nearest" });
};
document.getElementById("nordicLiveDrive").onclick = () => showPage("carrot", true);
document.getElementById("nordicCheckUpdate").onclick = event => checkNordicUpdate(event).catch(reportNordicError);
document.getElementById("nordicDeviceUpdate").onclick = event => checkNordicUpdate(event).catch(reportNordicError);
document.getElementById("nordicDeviceRoadViewer").onclick = () => window.CarrotToolsRuntime.openRoadViewerSettings();
document.getElementById("nordicDeviceSettings").onclick = async () => {
  showPage("setting", true);
  await switchSettingTab("device");
};
document.getElementById("nordicSettingsBack").onclick = async () => {
  await switchSettingTab("carrot");
  resetSettingPageToRoot();
};
let profileReturnScroll = 0;
const profilesHeader = document.getElementById("nordicProfilesHeader");
document.getElementById("nordicProfilesBack").onclick = () => history.back();
document.getElementById("nordicDeviceProfiles").onclick = async () => {
  profileReturnScroll = document.querySelector(".tools-scroll-stack")?.scrollTop || 0;
  showPage("setting", true);
  await loadSettings();
  if (!isCarrotSettingTabActive()) await switchSettingTab("carrot");
  resetSettingPageToRoot();
  history.replaceState({ ...history.state, deviceProfiles: true }, "");
  profilesHeader.hidden = false;
  const divider = document.querySelector("#groupList .setting-profile-divider:not(.setting-category-divider)");
  if (divider) divider.scrollIntoView({ block: "start" });
  else document.getElementById("btnSettingFabProfileAdd")?.scrollIntoView({ block: "nearest" });
  profilesHeader.scrollIntoView({ block: "start" });
};
bindDeviceAction(document, "nordicPowerOff", "/api/poweroff", getUIText("power_off_confirm", "Power off device?"));
const networkRetryDelays = [2000, 5000, 15000];
let deviceGeneration = 0;
let networkRetryTimer;
let lastNetworkLabel = "";

function stopNordicDevice() {
  ++deviceGeneration;
  clearTimeout(networkRetryTimer);
}

async function refreshNordicDevice() {
  stopNordicDevice();
  if (CURRENT_PAGE !== "tools" || document.hidden) return;
  const generation = deviceGeneration;
  const current = () => generation === deviceGeneration;
  const loading = getUIText("loading", "Loading…");
  let software, gitParams, wifi, modem;
  let retries = 0;
  let networkPending = true;
  let networkSettled = false;
  let failed = false;

  function paintNetwork() {
    if (!current()) return;
    const label = wifi || (networkPending && lastNetworkLabel) || modem;
    if (label) lastNetworkLabel = label;
    if (networkSettled && !label && !failed) lastNetworkLabel = "";
    const fallback = networkSettled ? getUIText(failed ? "device_tab_error" : "hybrid_unknown",
      failed ? "Failed to load device information." : "Unavailable") : loading;
    const previousOnError = networkSettled && failed && !modem && lastNetworkLabel;
    setText("deviceNetwork", previousOnError ? `${lastNetworkLabel} · ${getUIText("error", "Error")}`
      : label || lastNetworkLabel || fallback);
  }

  async function readNetwork() {
    let network;
    try {
      ({ network } = await getJson("/api/device_network"));
      if (!current()) return;
      failed = network?.scan_failed === true;
    } catch {
      if (!current()) return;
      failed = true;
    }
    networkPending = false;
    const active = Array.isArray(network?.wifi) && network.wifi.find(entry => entry?.connected === true);
    wifi = active && ["Wi-Fi", active.ssid].filter(Boolean).join(" · ");
    const retry = failed || network?.ready === false;
    networkSettled = !retry || retries >= networkRetryDelays.length;
    if (!networkSettled) networkRetryTimer = setTimeout(readNetwork, networkRetryDelays[retries++]);
    paintNetwork();
  }

  function paintVersion() {
    if (!current()) return;
    setText("deviceVersion", [software?.branch || gitParams?.GitBranch,
      (software?.commit || gitParams?.GitCommit)?.slice(0, 8)].filter(Boolean).join(" · ") || "—");
  }

  paintNetwork();
  setText("toolsRvValue", loading);
  await Promise.allSettled([
    readNetwork(),
    getJson("/api/tools/device_info").then(({ info }) => {
      if (current()) window.paintFoldIdentity?.(info?.identity?.device_type);
      software = info?.software;
      modem = [info?.connectivity?.technology, info?.connectivity?.state].filter(Boolean).join(" · ");
      paintVersion();
      paintNetwork();
    }, () => { if (current()) window.paintFoldIdentity?.(null); }),
    bulkGet(["GitBranch", "GitCommit"]).then(params => { gitParams = params; paintVersion(); }),
    getJson("/api/road-viewer/status").then(result => result.state, () => null).then(state => {
      if (current()) setText("toolsRvValue", roadViewerStatusLabel(state));
    }),
    window.CarrotToolsRuntime.refreshGitPullStatus(),
  ]);
}

function roadViewerStatusLabel(state) {
  return state ? getUIText("rv_state_" + state, state) : getUIText("hybrid_unknown", "Unavailable");
}

const themeMode = document.getElementById("nordicThemeMode");
window.setNordicThemeMode(document.documentElement.dataset.themeMode);
themeMode.onchange = event => window.setNordicThemeMode(event.target.value);

const sendUnsent = document.getElementById("sendAllPending");
const sendAll = document.getElementById("sendAllDashcam");
let pendingRevision = 0;
async function refreshPending() {
  const revision = ++pendingRevision;
  const [summary, connection] = await Promise.allSettled([
    window.CarrotLogsRuntime.dashcam.summarizeUnsent(),
    getJson("/api/road-viewer/status"),
  ]);
  if (revision !== pendingRevision) return;
  const state = connection.value?.state;
  const complete = summary.value && !summary.value.incomplete;
  const known = summary.value?.paired === true || (state === "connected" && complete && summary.value.total === 0);
  setText("pendingTotal", known ? nordicText(summary.value.incomplete ? "nordic_segments_min" : "v2_pending", {
    count: summary.value.count,
  }) : roadViewerStatusLabel(state && state !== "connected" ? state : null));
  sendAll.disabled = complete && summary.value.total === 0;
  sendUnsent.disabled = sendAll.disabled || (known && complete && summary.value.count === 0);
}
function refreshHybridRecordingSummary() {
  if (CURRENT_PAGE === "logs") refreshPending().catch(reportNordicError);
  if (CURRENT_PAGE === "home") refreshNordicHome({ full: true }).catch(reportNordicError);
}
window.addEventListener("carrot:roadviewercomplete", refreshHybridRecordingSummary);
window.addEventListener("carrot:dashcamchange", refreshHybridRecordingSummary);
sendAll.onclick = () => window.CarrotLogsRuntime.dashcam.uploadAll(false).catch(reportNordicError);
sendUnsent.onclick = () => window.CarrotLogsRuntime.dashcam.uploadAll(true).catch(reportNordicError);
document.addEventListener("visibilitychange", () => {
  if (CURRENT_PAGE === "tools") refreshNordicDevice().catch(reportNordicError);
});
window.addEventListener("carrot:pagechange", () => {
  clearInterval(nordicHomeTimer);
  if (CURRENT_PAGE !== "tools") stopNordicDevice();
  if (CURRENT_PAGE !== "home") nordicSummaryController?.abort();
  if (CURRENT_PAGE !== "setting") profilesHeader.hidden = true;
  if (CURRENT_PAGE === "tools") {
    refreshNordicDevice().catch(reportNordicError);
    if (profileReturnScroll) {
      const previous = profileReturnScroll;
      requestAnimationFrame(() => {
        document.querySelector(".tools-scroll-stack")?.scrollTo({ top: previous });
        profileReturnScroll = 0;
      });
    }
  }
  if (CURRENT_PAGE === "logs") refreshPending().catch(reportNordicError);
  if (CURRENT_PAGE === "home") {
    refreshNordicHome({ full: true }).catch(reportNordicError);
    nordicHomeTimer = setInterval(() => {
      if (!document.hidden) refreshNordicHome().catch(() => {});
    }, 10000);
  }
  if (CURRENT_PAGE === "setting") refreshNordicRecent().catch(() => {});
});
let nordicRecentTimer;
window.addEventListener("carrot:paramchange", () => {
  if (CURRENT_PAGE !== "setting") return;
  clearTimeout(nordicRecentTimer);
  nordicRecentTimer = setTimeout(() => refreshNordicRecent().catch(() => {}), 90);
});
window.addEventListener("carrot:languagechange", () => {
  if (CURRENT_PAGE === "setting") refreshNordicRecent().catch(() => {});
  if (CURRENT_PAGE === "home") refreshNordicHome({ full: true }).catch(() => {});
});

Object.assign(globalThis, { expandNordicAdvanced, revealNordicSetting, renderNordicMaster, paintNordicRow, refreshNordicRecent, confirmNordicSwitch });

globalThis.CarrotGlobalSearch = createGlobalSearch({
  text: (...args) => getUIText(...args),
  async settings() {
    await loadSettings();
    return rebuildSettingSearchEntries().filter(item => item.source === "carrot").map(entry => {
      const definition = findSettingItemByName(entry.name)?.item;
      const title = definition ? settingItemTitle(definition, entry.name) : entry.title;
      return { ...entry, title, haystack: `${entry.haystack || ""} ${title || ""}` };
    });
  },
  async values(entries) {
    const values = await bulkGet(entries.map(entry => entry.name));
    return Object.fromEntries(entries.map(entry => {
      const definition = findSettingItemByName(entry.name)?.item;
      return [entry.name, definition && values[entry.name] != null ? formatSettingDisplayValue(definition, values[entry.name]) : ""];
    }));
  },
  async records(offset, signal) {
    const page = await requestJson(`/api/dashcam/routes?offset=${offset}&limit=40&segment_limit=1`, { cache: "no-store", signal });
    return { ...page, routes: (page.routes || []).map(entry => {
      const start = entry.routeStartEpoch > 0 ? new Date(entry.routeStartEpoch * 1000) : null;
      const date = start ? start.toLocaleString(LANG) : entry.dateLabel || entry.route;
      const terms = start ? start.toLocaleDateString("sv-SE") : "";
      const ledger = entry.road_viewer;
      const pending = ledger?.paired ? nordicText("v2_pending", {
        count: Math.max(0, Number(ledger.total_segments) - Number(ledger.uploaded_segments)),
      }) : getUIText("hybrid_unknown", "Unavailable");
      return { route: entry.route, date, title: date, terms, pending, entry };
    }) };
  },
  async device() {
    const [git, rv] = await Promise.allSettled([
      window.CarrotToolsRuntime.refreshGitPullStatus(),
      getJson("/api/road-viewer/status"),
    ]);
    return [
      { id: "nordicDeviceUpdate", title: getUIText("nordic_check_update"), terms: "update software version 업데이트 버전", clue: [git.value?.head?.slice(0, 8), window.CarrotToolsRuntime.updateView.message].filter(Boolean).join(" · ") },
      { id: "nordicDeviceRoadViewer", title: getUIText("rv_settings"), terms: "send upload transfer 전송 연결", clue: rv.value?.state ? getUIText("rv_state_" + rv.value.state, rv.value.state) : "" },
      { id: "btnReboot", title: getUIText("hybrid_general_reboot"), terms: "reboot restart 재시작", clue: getUIText("v2_tools") },
      { id: "nordicThemeMode", title: getUIText("nordic_theme"), terms: "theme light dark", clue: getUIText("nordic_theme_" + document.documentElement.dataset.themeMode) },
    ];
  },
  async select(target) {
    if (target.kind === "setting") return openNordicSetting(target.id, { replaceHistory: true });
    if (target.kind === "logs") {
      showPage("logs", false);
      window.CarrotLogsRuntime.activateTab("dashcam");
      window.CarrotLogsRuntime.dashcam.openDetail(target.id, { push: false, entry: target.entry });
      history.replaceState({ page: "logs", route: target.id }, "");
      return;
    }
    showPage("tools", false);
    history.replaceState({ page: "tools", toolTarget: target.id }, "");
    document.getElementById(target.id)?.scrollIntoView({ block: "nearest" });
  },
});
