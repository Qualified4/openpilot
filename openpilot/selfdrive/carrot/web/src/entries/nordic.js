"use strict";

import { createGlobalSearch } from "../features/search/global.js";

function expandNordicAdvanced(group) {
  if (settingAdvancedOpen || getSettingDerivedModel().getGroupMeta(group)?.category !== "ADVANCED") return;
  settingAdvancedOpen = true;
  renderGroups({ animateGroups: false });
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

function renderNordicMaster() {
  const root = document.getElementById("nordicMaster");
  const catalog = getSettingGroupsForDisplay();
  const groups = catalog.filter(group => !group.virtual);
  if (!groups.length) return;
  const signature = JSON.stringify([LANG, groups.map(({group}) => [
    group, getSettingItemEntriesForGroup(group).map(({item}) => item.name),
  ])]);
  if (root.dataset.signature !== signature) {
    root.dataset.signature = signature;
    root.hidden = false;
    root.replaceChildren();
    const sections = new Map();
    const names = new Set();
    for (const group of groups) {
      const entries = getSettingItemEntriesForGroup(group.group);
      if (!entries.length && group.group !== "SYS_NET") continue;
      let section = root;
      if (group.category && group.category !== "FOCUS") {
        if (!sections.has(group.category)) {
          const details = document.createElement("details");
          const heading = document.createElement("summary");
          const category = SETTINGS.categories.find(item => item.id === group.category);
          heading.textContent = category?.[LANG] || group.category;
          details.appendChild(heading);
          if (group.category === "PROTECTED") {
            const notice = document.createElement("p");
            notice.className = "setting-protection-notice";
            notice.textContent = getUIText("setting_protection_notice");
            details.appendChild(notice);
          }
          root.appendChild(details);
          sections.set(group.category, details);
        }
        section = sections.get(group.category);
      }
      const heading = document.createElement("h3");
      heading.textContent = getSettingGroupLabel(group.group);
      section.appendChild(heading);
      let subgroup = "";
      for (const {item} of entries) {
        // Related settings sit together under a small label of their own.
        const related = window.CarrotNordicSettings.subgroupLabel(item.name, LANG);
        if (related && related !== subgroup) {
          const subheading = document.createElement("h4");
          subheading.className = "nordic-subgroup";
          subheading.textContent = related;
          section.appendChild(subheading);
        }
        subgroup = related;
        const button = document.createElement("button");
        button.type = "button";
        button.dataset.nordicSetting = item.name;
        button.dataset.groupId = group.group;
        const label = document.createElement("span");
        label.textContent = settingItemTitle(item, item.name);
        const protectedGroup = group.category === "PROTECTED";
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
        value.textContent = "—";
        button.append(label, value);
        if (getSettingControlConfig(item).kind === "toggle") {
          button.setAttribute("role", "switch");
          const status = document.createElement("small");
          status.className = "hybrid-switch-status";
          status.setAttribute("aria-live", "polite");
          label.appendChild(status);
          button.disabled = true;
        }
        button.onclick = async () => {
          if (button.getAttribute("role") !== "switch") {
            const scroll = document.getElementById("settingScreenGroups");
            history.replaceState({ ...history.state, nordicScroll: scroll?.scrollTop || 0 }, "");
            showSettingScreen("items", false);
            await selectSettingDetail(group.group, item.name);
            return;
          }
          if (button.disabled) return;
          const status = label.querySelector(".hybrid-switch-status");
          const next = button.getAttribute("aria-checked") === "true" ? 0 : 1;
          button.dataset.saving = "true";
          button.disabled = true;
          let failed = false;
          try {
            if (!await confirmNordicSwitch(item, group.category, next)) return;
            status.textContent = getUIText("hybrid_saving", "Saving…");
            const receipt = await writeParam(item.name, next);
            cacheSettingValue(item.name, receipt.value, group.group);
            paintNordicRow(button, receipt.value);
          } catch (error) {
            failed = true;
            reportNordicError(error);
          } finally {
            delete button.dataset.saving;
            button.disabled = button.dataset.hasValue !== "true";
            status.textContent = failed ? getUIText("hybrid_save_failed", "Save failed · Try again")
              : getUIText("hybrid_immediate", "Saves immediately");
          }
        };
        section.appendChild(button);
        names.add(item.name);
      }
      if (group.group === "SYS_NET") {
        const anchor = document.createElement("div");
        anchor.id = "nordicMapbox";
        section.appendChild(anchor);
      }
    }
    for (const section of sections.values()) {
      section.querySelector("summary").append(` (${section.querySelectorAll("[data-nordic-setting]").length})`);
    }
    bulkGet([...names]).then(values => {
      if (root.dataset.signature !== signature) return;
      for (const row of root.querySelectorAll("[data-nordic-setting]")) {
        paintNordicRow(row, values[row.dataset.nordicSetting]);
      }
    }).catch(reportNordicError);
    window.CarrotMapboxTokenSettings?.sync();
  }
  const matches = settingInlineSearchQuery ? new Set(getSettingInlineSearchResults().entries.map(entry => entry.item.name)) : null;
  for (const row of root.querySelectorAll("[data-nordic-setting]")) {
    const selected = row.dataset.nordicSetting === CURRENT_SETTING_DETAIL;
    row.setAttribute("aria-current", String(selected));
    if ((selected || matches?.has(row.dataset.nordicSetting)) && row.closest("details")) row.closest("details").open = true;
  }
}

function paintNordicRow(row, raw) {
  const item = findSettingItemByName(row.dataset.nordicSetting)?.item;
  if (!item) return;
  if (row.getAttribute("role") === "switch") {
    row.setAttribute("aria-checked", String(raw === true || Number(raw) === 1));
    row.dataset.hasValue = String(raw != null);
    row.disabled = raw == null || row.dataset.saving === "true";
    row.lastElementChild.textContent = "";
    const status = row.querySelector(".hybrid-switch-status");
    if (status && !row.dataset.saving) status.textContent = getUIText("hybrid_immediate", "Saves immediately");
  } else {
    row.lastElementChild.textContent = formatSettingDisplayValue(item, raw);
  }
}

function reportNordicError(error) {
  showAppToast(error?.message || getUIText("failed", "Failed"), { tone: "error" });
}

let nordicHistoryRequest = 0;
async function refreshNordicRecent() {
  const request = ++nordicHistoryRequest;
  const strip = document.getElementById("nordicRecent");
  const rows = document.getElementById("nordicRecentRows");
  if (CURRENT_PAGE !== "setting" || !isCarrotSettingTabActive()) {
    strip.hidden = true;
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
    undo.textContent = "↶";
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
  rows.replaceChildren(fragment);
  strip.hidden = !changes.length;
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
  const preferences = [...nordicQuickKeys, "IsOnroad", "IsOffroad", "CarSelected3", "CarName", "GitBranch", "GitCommit"];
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
    : modelStatus?.jetlink?.severity === "ok" ? nordicText("nordic_egpu_online")
      : modelStatus ? nordicText(modelStatus.available ? "nordic_egpu_standby" : "nordic_egpu_offline") : "";
  const branch = values.GitBranch || git.value?.branch;
  const fullCommit = typeof values.GitCommit === "string" && values.GitCommit || git.value?.head || "";
  const commit = fullCommit.slice(0, 7);
  const state = document.getElementById("nordicHomeStatus");
  state.dataset.online = String(online);
  const hero = document.getElementById("nordicHero");
  hero.dataset.drive = !online ? "offline" : ["1", "true"].includes(on) ? "onroad" : ["1", "true"].includes(off) ? "offroad" : "online";
  hero.dataset.egpu = modelStatus?.active ? "active" : modelStatus?.jetlink?.severity === "ok" ? "online" : "off";
  setText("nordicCarName", resolveCurrentCarLabel(values) || "CarrotPilot");
  setText("nordicHomeTitle", on === "1" || on === "true" ? nordicText("v2_driving") : off === "1" || off === "true" ? nordicText("v2_ready") : nordicText("nordic_home"));
  setText("nordicHomeDriveState", driveStatus);
  setText("nordicHomeActiveModel", [currentModel, egpuLabel].filter(Boolean).join(" · "));
  setText("nordicHomeVersion", [branch, commit].filter(Boolean).join(" · "));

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
    showAppToast(view.message, { tone: view.hasError ? "error" : "hint" });
    if (button.id === "nordicCheckUpdate" && CURRENT_PAGE === "home") showPage("tools", true);
    if (CURRENT_PAGE === "tools") {
      document.getElementById(view.ready ? "btnUpdateReboot" : view.hasUpdates ? "btnGitPull" : "nordicDeviceUpdate")
        ?.scrollIntoView({ block: "nearest" });
    }
  } finally {
    button.textContent = nordicText("nordic_check_update");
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
document.getElementById("nordicHomeModel").onclick = async () => {
  showPage("tools", true);
  const open = () => document.getElementById("btnChangeModel");
  if (!open()) await window.CarrotEgpuModel.refresh();
  if (CURRENT_PAGE === "tools") open()?.click();
};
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
  setText("deviceRvStatus", loading);
  await Promise.allSettled([
    readNetwork(),
    getJson("/api/tools/device_info").then(({ info }) => {
      software = info?.software;
      modem = [info?.connectivity?.technology, info?.connectivity?.state].filter(Boolean).join(" · ");
      paintVersion();
      paintNetwork();
    }),
    bulkGet(["GitBranch", "GitCommit"]).then(params => { gitParams = params; paintVersion(); }),
    getJson("/api/road-viewer/status").then(result => result.state, () => null).then(state => {
      if (current()) setText("deviceRvStatus", roadViewerStatusLabel(state));
    }),
    window.CarrotToolsRuntime.refreshGitPullStatus(),
  ]);
}

function roadViewerStatusLabel(state) {
  return state ? getUIText("rv_state_" + state, state) : getUIText("hybrid_unknown", "Unavailable");
}

const themeMode = document.getElementById("nordicThemeMode");
themeMode.value = document.documentElement.dataset.themeMode;
themeMode.onchange = () => window.setNordicThemeMode(themeMode.value);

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

Object.assign(globalThis, { expandNordicAdvanced, renderNordicMaster, paintNordicRow, refreshNordicRecent, confirmNordicSwitch });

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
      { id: "nordicThemeMode", title: getUIText("nordic_theme"), terms: "theme light dark", clue: getUIText("nordic_theme_" + themeMode.value) },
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
