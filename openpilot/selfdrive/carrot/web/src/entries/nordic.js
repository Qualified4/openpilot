"use strict";

function expandNordicAdvanced(group) {
  if (settingAdvancedOpen || getSettingDerivedModel().getGroupMeta(group)?.category !== "ADVANCED") return;
  settingAdvancedOpen = true;
  renderGroups({ animateGroups: false });
}

async function openNordicSetting(name) {
  showPage("setting", true);
  await loadSettings();
  if (!isCarrotSettingTabActive()) await switchSettingTab("carrot");
  const entry = rebuildSettingSearchEntries().find(item => item.name === name && item.source !== "profile");
  if (!entry || CURRENT_PAGE !== "setting") return;
  expandNordicAdvanced(entry.group);
  if (entry.searchOnly) {
    await applySettingInlineSearch(entry.name);
    await selectSettingDetail(SETTING_INLINE_SEARCH_GROUP, name);
  } else {
    const target = entry.detailParent || name;
    await activateSettingGroup(entry.group, true, { animateItems: false });
    await selectSettingDetail(entry.group, target);
    if (target !== name) focusSettingItem(name);
  }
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
      for (const {item} of entries) {
        const button = document.createElement("button");
        button.type = "button";
        button.dataset.nordicSetting = item.name;
        button.dataset.groupId = group.group;
        const label = document.createElement("span");
        label.textContent = settingItemTitle(item, item.name);
        const value = document.createElement("strong");
        value.textContent = "—";
        button.append(label, value);
        if (getSettingControlConfig(item).kind === "toggle") {
          button.setAttribute("role", "switch");
          button.disabled = true;
        }
        button.onclick = async () => {
          try {
            if (button.getAttribute("role") === "switch") {
              button.disabled = true;
              const receipt = await writeParam(item.name, button.getAttribute("aria-checked") === "true" ? 0 : 1);
              cacheSettingValue(item.name, receipt.value, group.group);
              paintNordicRow(button, receipt.value);
            } else {
              showSettingScreen("items", false);
              await selectSettingDetail(group.group, item.name);
              history.replaceState({ ...history.state, nordicList: true }, "");
            }
          } catch (error) { reportNordicError(error); }
          finally { button.disabled = false; }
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
    row.disabled = raw == null;
    row.lastElementChild.textContent = "";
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
let nordicUpdateState = null;
let nordicHomeTimer;
let nordicHomeRequest = 0;

function nordicText(key, vars) {
  return getUIText(key, "", vars);
}

function paintNordicUpdateStatus(status) {
  if (status) nordicUpdateState = status;
  const state = nordicUpdateState;
  const busy = state?.state === "busy" || ["waiting", "running", "pulling", "rebooting"].includes(state?.auto_update?.status);
  const count = Math.max(0, Number(state?.behind) || 0);
  const message = busy ? nordicText("nordic_update_busy")
    : state?.available ? count ? nordicText("nordic_update_count", { count }) : nordicText("nordic_latest")
      : nordicText("nordic_update_unknown");
  setText("deviceUpdateState", message);
  setText("nordicUpdateStatus", message);
  document.getElementById("nordicUpdateStatus").dataset.available = String(Boolean(count && !busy));
}

async function refreshNordicHome({ full = false } = {}) {
  const request = ++nordicHomeRequest;
  const preferences = [...nordicQuickKeys, "IsOnroad", "IsOffroad", "CarSelected3", "CarName", "GitBranch", "GitCommit"];
  const [snapshot, params, model, git, summary] = await Promise.allSettled([
    window.CarrotSettingsStore.preload(),
    bulkGet(preferences),
    getJson("/api/egpu/model"),
    full ? window.CarrotToolsRuntime.refreshGitPullStatus({ ttlMs: 0 }) : Promise.resolve(nordicUpdateState),
    full ? window.CarrotLogsRuntime.dashcam.summarizeUnsent() : Promise.resolve(null),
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
  const pending = Number(git.value?.behind) || 0;
  const state = document.getElementById("nordicHomeStatus");
  state.dataset.online = String(online);
  setText("nordicCarName", resolveCurrentCarLabel(values) || "CarrotPilot");
  setText("nordicHomeTitle", on === "1" || on === "true" ? nordicText("v2_driving") : off === "1" || off === "true" ? nordicText("v2_ready") : nordicText("nordic_home"));
  state.textContent = [driveStatus, currentModel, egpuLabel, [branch, commit].filter(Boolean).join(" · "),
    pending > 0 ? nordicText("nordic_update_count", { count: pending }) : ""].filter(Boolean).join(" · ");
  paintNordicUpdateStatus(git.value);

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

  if (summary.value) {
    const { count, firstRoute, incomplete } = summary.value;
    nordicFirstUnsentRoute = firstRoute;
    setText("nordicUnsentCount", nordicText(incomplete ? "nordic_segments_min" : "nordic_segments", { count }));
    setText("nordicHomeLogs", nordicText(firstRoute ? "nordic_send_recent" : "nordic_view_logs"));
  } else if (summary.status === "rejected") {
    nordicFirstUnsentRoute = null;
    setText("nordicUnsentCount", "—");
    setText("nordicHomeLogs", nordicText("nordic_view_logs"));
  }
}

async function checkNordicUpdate() {
  const button = document.getElementById(CURRENT_PAGE === "home" ? "nordicCheckUpdate" : "nordicDeviceUpdate");
  button.disabled = true;
  try {
    const status = await window.CarrotToolsRuntime.refreshGitPullStatus({ force: true });
    paintNordicUpdateStatus(status);
    if (!status?.available) {
      showAppToast(nordicText("nordic_update_unknown"), { tone: "error" });
    } else if (Number(status.behind) > 0) {
      showPage("tools", true);
      document.getElementById("btnGitPull").focus();
    } else {
      showAppToast(nordicText(status.state === "busy" ? "nordic_update_busy" : "nordic_latest"));
    }
  } finally {
    button.disabled = false;
  }
}

document.getElementById("nordicHomeLogs").onclick = () => {
  showPage("logs", true);
  window.CarrotLogsRuntime.activateTab("dashcam");
  if (nordicFirstUnsentRoute) window.CarrotLogsRuntime.dashcam.uploadUnsent(nordicFirstUnsentRoute);
};
document.getElementById("nordicHomeModel").onclick = async () => {
  showPage("tools", true);
  const open = () => document.getElementById("btnChangeModel");
  if (!open()) await window.CarrotEgpuModel.refresh();
  if (CURRENT_PAGE === "tools") open()?.click();
};
document.getElementById("nordicHomeReboot").onclick = () => {
  showPage("tools", true);
  document.getElementById("btnReboot").click();
};
document.getElementById("nordicLiveDrive").onclick = () => showPage("carrot", true);
document.getElementById("nordicCheckUpdate").onclick = () => checkNordicUpdate().catch(reportNordicError);
document.getElementById("nordicDeviceUpdate").onclick = () => checkNordicUpdate().catch(reportNordicError);
document.getElementById("nordicDeviceRoadViewer").onclick = () => window.CarrotToolsRuntime.openRoadViewerSettings();
document.getElementById("nordicDeviceSettings").onclick = async () => {
  showPage("setting", true);
  await switchSettingTab("device");
};
document.getElementById("nordicSettingsBack").onclick = async () => {
  await switchSettingTab("carrot");
  resetSettingPageToRoot();
};
document.getElementById("nordicDeviceProfiles").onclick = async () => {
  showPage("setting", true);
  await loadSettings();
  if (!isCarrotSettingTabActive()) await switchSettingTab("carrot");
  resetSettingPageToRoot();
  const divider = document.querySelector("#groupList .setting-profile-divider:not(.setting-category-divider)");
  if (divider) divider.scrollIntoView({ block: "start" });
  else document.getElementById("btnSettingFabProfileAdd").focus();
};
bindDeviceAction(document, "nordicPowerOff", "/api/poweroff", getUIText("power_off_confirm", "Power off device?"));
async function refreshNordicDevice() {
  const [device, roadViewer, update, params] = await Promise.allSettled([
    getJson("/api/tools/device_info"), getJson("/api/road-viewer/status"),
    window.CarrotToolsRuntime.refreshGitPullStatus(), bulkGet(["GitBranch", "GitCommit"]),
  ]);
  const info = device.value?.info;
  const software = info?.software;
  setText("deviceVersion", [software?.branch || params.value?.GitBranch, (software?.commit || params.value?.GitCommit)?.slice(0, 8)].filter(Boolean).join(" · ") || "—");
  setText("deviceNetwork", [info?.connectivity?.technology, info?.connectivity?.state].filter(Boolean).join(" · ") || "—");
  const state = roadViewer.value?.state;
  setText("deviceRvStatus", state === "connected" ? nordicText("v2_connected") : state === "disconnected" ? nordicText("v2_disconnected") : "—");
  paintNordicUpdateStatus(update.value);
}

const themeMode = document.getElementById("nordicThemeMode");
themeMode.value = document.documentElement.dataset.themeMode;
themeMode.onchange = () => window.setNordicThemeMode(themeMode.value);

const sendAll = document.getElementById("sendAllPending");
let pendingRevision = 0;
async function refreshPending() {
  const revision = ++pendingRevision;
  sendAll.disabled = true;
  const { count } = await window.CarrotLogsRuntime.dashcam.summarizeUnsent();
  if (revision !== pendingRevision) return;
  setText("pendingTotal", nordicText("v2_pending", { count }));
  sendAll.disabled = !count;
}
window.addEventListener("carrot:roadviewercomplete", () => {
  if (CURRENT_PAGE === "logs") refreshPending().catch(reportNordicError);
});
sendAll.onclick = async () => {
  const revision = pendingRevision;
  sendAll.disabled = true;
  try { await window.CarrotLogsRuntime.dashcam.uploadAllUnsent(); }
  catch (error) { reportNordicError(error); }
  finally { if (revision === pendingRevision) refreshPending().catch(reportNordicError); }
};
window.addEventListener("carrot:pagechange", () => {
  clearInterval(nordicHomeTimer);
  if (CURRENT_PAGE === "tools") refreshNordicDevice().catch(reportNordicError);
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

Object.assign(globalThis, { expandNordicAdvanced, renderNordicMaster, paintNordicRow, refreshNordicRecent });
