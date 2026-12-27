import { openRoadViewerSettings } from "../road_viewer/index.js";
import { localVoice } from './local_voice.js';
"use strict";

import { handleWebAutoUpdateStatus, openWebSettingsDialog } from "./web_settings/controller.js";
import { openAssistantDialog } from "./assistant.js";
import {
  bindToolsDeviceInfoCopy,
  buildToolsDeviceInfoDialog,
  legacyToolsDeviceInfo,
} from "./device_info.js";
import { loadStorage } from "./storage.js";

// Tools page — meta info, output console, action runners, initToolsPage which
// binds all the tool buttons. (Branch picker modal + branch utilities live in
// pages/branch.js since they are also used by the standalone Branch page.)

let toolsMetaLoadPromise = null;
let toolsMetaLoadedAt = 0;
let toolsMetaLastValues = null;
let gitPullStatus = null;
let gitPullStatusRevision = 0;
let gitPullStatusPromise = null;
let manualGitCheckPromise = null;
let updateRestart = null;
let gitPullStatusLoadedAt = 0;
let gitPullStatusTimer = null;
let gitPullStatusVisibilityBound = false;
let uiWarmupTimer = null;
let toolsLogHistoryClosing = false;

function isToolsPortraitMode() {
  return Boolean(window.matchMedia?.("(width < 850px)")?.matches);
}

function pushToolsLogHistoryState() {
  if (CURRENT_PAGE !== "tools" || !isToolsPortraitMode() || history.state?.toolsLogPanel) return;
  const base = (history.state && history.state.page === "tools") ? history.state : { page: "tools" };
  history.pushState({ ...base, page: "tools", toolsLogPanel: true }, "");
}

function popToolsLogHistoryState() {
  if (!history.state?.toolsLogPanel || toolsLogHistoryClosing) return;
  toolsLogHistoryClosing = true;
  history.back();
  window.setTimeout(() => {
    toolsLogHistoryClosing = false;
  }, 360);
}

function bindToolsLogHistoryDismiss() {
  if (document.body?.dataset.toolsLogHistoryDismissBound === "1") return;
  if (document.body) document.body.dataset.toolsLogHistoryDismissBound = "1";
  window.addEventListener("popstate", (event) => {
    if (toolsLogHistoryClosing) {
      toolsLogHistoryClosing = false;
      event.stopImmediatePropagation();
      return;
    }
    const page = document.getElementById("pageTools");
    if (!page?.classList.contains("tools-log-expanded") || !isToolsPortraitMode() || event.state?.toolsLogPanel) return;
    setToolsLogExpanded(false, { syncHistory: false });
    toolsLogHistoryClosing = false;
    event.stopImmediatePropagation();
  }, true);
}

const GIT_PULL_STATUS_CLIENT_INTERVAL_MS = 10000;
const UPDATE_RESTART_TIMEOUT_MS = 120000;
const TOOLS_NOTIFICATION_MAX_ENTRIES = 20;

let toolsOutHistory = "";
let toolsOutCurrentBlock = "";
let toolsNotificationJobs = [];
let toolsNotificationRefreshPromise = null;
let toolsLogAttentionTimer = null;
let toolsUpdateAgoTimer = null;

function normalizeToolsOutText(s) {
  return String(s ?? "").replace(/\s+$/, "");
}

function pruneToolsOutHistoryText(text) {
  return normalizeToolsOutText(text)
    .split(/\n{2,}/)
    .map((entry) => entry.trim())
    .filter(Boolean)
    .slice(-TOOLS_NOTIFICATION_MAX_ENTRIES)
    .join("\n\n");
}

function toolJobTimestamp(job) {
  const updatedAt = Number(job?.updated_at || 0);
  const createdAt = Number(job?.created_at || 0);
  return Number.isFinite(updatedAt) && updatedAt > 0 ? updatedAt : (Number.isFinite(createdAt) ? createdAt : 0);
}

function sortToolNotificationJobs(jobs) {
  return jobs
    .slice()
    .sort((a, b) => toolJobTimestamp(b) - toolJobTimestamp(a))
    .slice(0, TOOLS_NOTIFICATION_MAX_ENTRIES)
    .sort((a, b) => toolJobTimestamp(a) - toolJobTimestamp(b));
}

function setToolNotificationJobs(jobs) {
  toolsNotificationJobs = sortToolNotificationJobs(Array.isArray(jobs) ? jobs.filter((job) => job?.id) : []);
}

function upsertToolNotificationJob(job) {
  if (!job?.id) return;
  const next = toolsNotificationJobs.filter((item) => item?.id !== job.id);
  next.push(job);
  setToolNotificationJobs(next);
}

async function refreshToolsNotificationJobs() {
  if (toolsNotificationRefreshPromise) return toolsNotificationRefreshPromise;
  toolsNotificationRefreshPromise = getJson("/api/tools/jobs")
    .then((res) => {
      setToolNotificationJobs(res.jobs || []);
      renderToolsOut();
      return toolsNotificationJobs;
    })
    .finally(() => {
      toolsNotificationRefreshPromise = null;
    });
  return toolsNotificationRefreshPromise;
}

function scrollToolsLogToBottom(delay = 0) {
  window.setTimeout(() => {
    const target = document.querySelector("#toolsOut .tools-console-log__body") || document.getElementById("toolsOut");
    if (!target) return;
    target.scrollTop = target.scrollHeight;
  }, delay);
}

function pulseToolsLogPanel() {
  const page = document.getElementById("pageTools");
  if (!page || page.classList.contains("tools-log-expanded")) {
    return;
  }
  page.classList.add("tools-log-attention");
  if (toolsLogAttentionTimer) window.clearTimeout(toolsLogAttentionTimer);
  toolsLogAttentionTimer = window.setTimeout(() => {
    page.classList.remove("tools-log-attention");
    toolsLogAttentionTimer = null;
  }, 3200);
}

let toolsUnderlyingScroll = null;

function setToolsLogExpanded(expanded, options = {}) {
  const page = document.getElementById("pageTools");
  if (!page) return;
  const wasExpanded = page.classList.contains("tools-log-expanded");
  const stack = page.querySelector(".tools-scroll-stack");
  if (expanded && !wasExpanded && stack) toolsUnderlyingScroll = stack.scrollTop;
  page.classList.toggle("tools-log-expanded", expanded);
  document.querySelectorAll("#btnToolsNotifications, .fold-bell").forEach((bell) => bell.setAttribute("aria-expanded", String(expanded)));
  const backdrop = document.getElementById("toolsNotificationsBackdrop");
  if (backdrop) backdrop.hidden = !expanded;
  document.getElementById("toolsOut")?.setAttribute("aria-expanded", expanded ? "true" : "false");
  const meta = document.getElementById("toolsMeta");
  if (meta) meta.setAttribute("aria-expanded", expanded ? "true" : "false");
  if (expanded && !wasExpanded && options.syncHistory !== false) pushToolsLogHistoryState();
  if (!expanded && wasExpanded) {
    const previous = toolsUnderlyingScroll;
    toolsUnderlyingScroll = null;
    if (previous !== null && stack) requestAnimationFrame(() => stack.scrollTo({ top: previous }));
    if (options.syncHistory !== false) popToolsLogHistoryState();
  }
  if (expanded) {
    page.classList.remove("tools-log-attention");
    if (toolsLogAttentionTimer) {
      window.clearTimeout(toolsLogAttentionTimer);
      toolsLogAttentionTimer = null;
    }
    window.CarrotToolsNotifications?.focusLatest?.({ expand: false, smoothOnce: true });
  }
  if (!window.CarrotToolsNotifications?.render) {
    scrollToolsLogToBottom();
    scrollToolsLogToBottom(280);
  }
}

function syncToolsUnreadCount() {
  const count = document.getElementById("toolsUnreadCount");
  if (!count) return;
  const unread = window.CarrotToolsNotifications?.unreadCount?.() || 0;
  count.hidden = !unread;
  count.textContent = String(unread);
}

function renderToolsOut() {
  const out = document.getElementById("toolsOut");
  if (!out) return;
  const historyText = normalizeToolsOutText(toolsOutHistory);
  const currentText = normalizeToolsOutText(toolsOutCurrentBlock);

  document.getElementById("pageTools").classList.toggle("has-notifications", Boolean(toolsNotificationJobs.length || historyText || currentText));
  if (window.CarrotToolsNotifications?.render) {
    window.CarrotToolsNotifications.render(out, {
      jobs: toolsNotificationJobs,
      historyText,
      currentText,
    }, {
      onClear: clearToolsNotificationHistory,
      onClose: () => setToolsLogExpanded(false),
    });
  } else {
    out.textContent = currentText || historyText || " ";
    requestAnimationFrame(() => scrollToolsLogToBottom());
    scrollToolsLogToBottom(280);
  }
  syncToolsUnreadCount();
}

async function clearToolsNotificationHistory() {
  const out = document.getElementById("toolsOut");
  const hasCards = Boolean(out?.querySelector(".tools-console-log__card"));
  if (hasCards) {
    out.classList.add("is-clearing");
    await new Promise((resolve) => window.setTimeout(resolve, 180));
  }
  toolsOutHistory = "";
  toolsOutCurrentBlock = "";
  let jobsAfterClear = [];
  try {
    const res = await requestJson("/api/tools/jobs", { method: "DELETE" });
    jobsAfterClear = res.jobs || [];
  } catch {
    jobsAfterClear = toolsNotificationJobs.filter((job) => String(job?.status || "") === "running");
  }
  out?.classList.remove("is-clearing");
  setToolNotificationJobs(jobsAfterClear);
  window.CarrotToolsNotifications?.resetDetail?.();
  renderToolsOut();
  if (!toolsNotificationJobs.length) setToolsLogExpanded(false);
}

function toolsOutSet(s) {
  toolsOutCurrentBlock = normalizeToolsOutText(s);
  renderToolsOut();
  pulseToolsLogPanel();
}

function toolsOutAppend(s) {
  const next = normalizeToolsOutText(s);
  if (!next) return;
  toolsOutHistory = pruneToolsOutHistoryText(toolsOutHistory ? `${toolsOutHistory}\n\n${next}` : next);
  renderToolsOut();
  pulseToolsLogPanel();
}

function toolsOutCommitCurrent() {
  if (!toolsOutCurrentBlock) return;
  toolsOutAppend(toolsOutCurrentBlock);
  toolsOutCurrentBlock = "";
  renderToolsOut();
}

function toolsLogNotice(message, options = {}) {
  const text = normalizeToolsOutText(message);
  if (!text) return;
  const label = options.label ? String(options.label).trim() : "notice";
  const now = Date.now() / 1000;
  const tempId = `client-${Math.round(now * 1000).toString(36)}`;
  upsertToolNotificationJob({
    id: tempId,
    action: label,
    payload: { notice: true },
    status: "done",
    log: text,
    progress: 100,
    message: "",
    result: { ok: true, out: text },
    created_at: now,
    updated_at: now,
  });
  renderToolsOut();
  pulseToolsLogPanel();
  postJson("/api/tools/jobs/notice", { action: label, message: text })
    .then((res) => {
      toolsNotificationJobs = toolsNotificationJobs.filter((job) => job?.id !== tempId);
      if (res.job) upsertToolNotificationJob(res.job);
      else setToolNotificationJobs(res.jobs || toolsNotificationJobs);
      renderToolsOut();
    })
    .catch(() => {
      toolsNotificationJobs = toolsNotificationJobs.filter((job) => job?.id !== tempId);
      toolsOutAppend(`[${label}]\n${text}`);
    });
  if (options.meta !== false) toolsMetaSet(text.split("\n")[0]);
  if (options.clearProgress !== false) toolsProgressSet(null, { active: false });
}

function renderGitPullStatus(status = {}, restart = null) {
  const button = document.getElementById("btnGitPull");
  const badge = document.getElementById("gitPullBadge");
  const navButton = (typeof btnTools !== "undefined" && btnTools) ? btnTools : document.getElementById("btnTools");
  if (!button || !badge) return;

  const updateCard = document.getElementById("updateCard");
  const confirming = restart?.phase === "confirming";
  const { ready, behind, waiting, hasError, hasUpdates, diverged, rebooting, rebootFailed, message, updateActive } = gitUpdateView(status, restart);
  const homeUpdate = document.getElementById("nordicHomeUpdate");
  if (homeUpdate) homeUpdate.dataset.updateActive = String(updateActive);
  const label = waiting ? "…" : hasUpdates ? String(behind) : hasError ? "X" : "✓";
  // Downloading and applying are separate buttons: once an update is staged,
  // the download button gives way to "reboot to apply".
  button.hidden = rebooting || !hasUpdates;
  button.classList.toggle("has-updates", hasUpdates);
  const summary = redactUpdateText(message);
  button.title = summary;
  document.getElementById("gitPullLabel").textContent = getUIText("dev_pull", "Download update");
  const forceSync = document.getElementById("btnGitForceSync");
  if (forceSync) forceSync.hidden = !diverged;
  const homeSync = document.getElementById("foldSync");
  if (homeSync) homeSync.hidden = !diverged;
  const applyLabel = getUIText("nordic_reboot_apply", "Reboot to apply");
  const apply = document.getElementById("btnUpdateReboot");
  if (apply) {
    apply.hidden = !(rebooting || ready);
    apply.disabled = Boolean(restart);
    if (rebooting) apply.setAttribute?.("aria-busy", "true");
    else apply.removeAttribute?.("aria-busy");
    apply.textContent = rebooting ? getUIText("nordic_update_restart_pending", "Waiting for restart…") : applyLabel;
  }
  const homeReboot = document.getElementById("nordicHomeReboot");
  if (homeReboot) {
    homeReboot.dataset.ready = String(ready);
    homeReboot.textContent = ready ? applyLabel : getUIText("nordic_reboot", "Restart");
  }
  badge.hidden = !hasUpdates;
  badge.textContent = label;
  badge.dataset.state = waiting ? "waiting" : hasUpdates ? "updates" : hasError ? "error" : "current";

  if (navButton) {
    const previousCount = navButton.dataset.gitBehind;
    navButton.classList.toggle("has-git-updates", hasUpdates);
    if (hasUpdates) navButton.dataset.gitBehind = label;
    else navButton.removeAttribute("data-git-behind");
    if (previousCount !== navButton.dataset.gitBehind) globalThis.realignNavIndicator?.();
  }
  if (updateCard) {
    updateCard.dataset.updateState = rebooting ? "rebooting" : ready ? "ready"
      : waiting ? "working" : hasUpdates ? "available" : "current";
  }
  const check = document.getElementById("nordicDeviceUpdate");
  if (check) check.hidden = Boolean(rebooting || ready || waiting || hasUpdates);
  const step = rebooting || confirming ? 4 : ready ? 3 : waiting || hasUpdates ? 2 : 1;
  for (let index = 1; index <= 4; index += 1) {
    const node = document.getElementById(`updateStep${index}`);
    if (node) {
      node.dataset.complete = String(index < step);
      if (index === step) node.setAttribute?.("aria-current", "step");
      else node.removeAttribute?.("aria-current");
    }
  }
  const target = document.getElementById("hybridUpdateTarget");
  if (target) {
    target.hidden = !ready || !status.staged_update?.target_commit;
    target.textContent = [status.staged_update?.from_commit, status.staged_update?.target_commit]
      .filter(Boolean).map(commit => commit.slice(0, 8)).join(" → ");
  }
  for (const id of ["homeUpdateDetail", "deviceUpdateDetail"]) {
    const detail = document.getElementById(id);
    if (!detail) continue;
    detail.dataset.error = String(rebootFailed);
    detail.textContent = rebootFailed ? "⚠" : "ⓘ";
    const title = getUIText(id === "homeUpdateDetail" ? "nordic_device_update" : "v2_software", "Update");
    detail.setAttribute?.("aria-label", title + " · " + getUIText("fold_more", "More"));
  }
  for (const id of ["deviceUpdateState", "nordicUpdateStatus"]) {
    const element = document.getElementById(id);
    if (element) {
      element.textContent = summary;
      element.dataset.available = String(hasUpdates);
    }
  }
}

function redactUpdateText(text) {
  return String(text)
    .replace(/(https?:\/\/)[^/\s@]+@/gi, "$1***@")
    .replace(/(authorization\s*:\s*|bearer\s+)[^\r\n]+/gi, "$1***")
    .replace(/((?:token|password|secret|api[_-]?key|signature)["']?\s*[:=]\s*["']?)[^\s&"',]+/gi, "$1***");
}

// One short line for a card; the toast and the log keep the full text.
function updateFailureReason(text) {
  const line = redactUpdateText(text || "").split("\n").map(part => part.trim()).filter(Boolean).pop() || "";
  const reason = line.replace(/^(fatal|error):\s*/i, "").replace(/^unable to access '[^']*':\s*/i, "");
  return reason.length > 60 ? `${reason.slice(0, 59)}…` : reason;
}

function updateFailureMessage(status, auto) {
  const join = (message, ...details) => [message, ...details.filter(Boolean)].join(" · ");
  if (status.request_error) {
    return join(getUIText("nordic_update_request_failed", "Device did not answer"), updateFailureReason(status.request_error));
  }
  if (status.state === "fetch_error") {
    return join(getUIText("nordic_update_fetch_failed", "Cannot reach the update server"),
      updateFailureReason(status.fetch_error || status.error));
  }
  if (status.state === "no_upstream") return getUIText("nordic_update_no_upstream", "No update branch is set");
  if (status.state === "error") {
    return join(getUIText("nordic_update_git_failed", "Cannot read the installed version"), updateFailureReason(status.error));
  }
  if (auto.status === "reboot_blocked") {
    return join(getUIText("nordic_update_reboot_blocked", "Automatic reboot blocked"), auto.error_code);
  }
  if (auto.error_code === "reboot_monitor_failed") {
    return join(getUIText("nordic_update_reboot_failed", "Automatic reboot failed"),
      updateFailureReason(auto.error), auto.error_code);
  }
  if (auto.status === "error") {
    return join(getUIText("nordic_update_auto_failed", "Automatic update failed"),
      updateFailureReason(auto.error), auto.error_code);
  }
  return getUIText("nordic_update_unknown", "Update status unavailable");
}

function gitUpdateView(status = {}, restart = null) {
  const rebooting = restart?.phase === "requested";
  const auto = status.auto_update || {};
  const behind = status.behind;
  const failed = ["error", "reboot_blocked"].includes(auto.status);
  const jobs = typeof toolsNotificationJobs === "undefined" ? [] : toolsNotificationJobs;
  const updating = !failed && (status.state === "busy" || auto.status === "waiting");
  const waiting = updating || jobs.some(job => job?.status === "running" && /^(git_|rebuild_all$)/.test(job.action));
  const trialPending = auto.status === "waiting" && auto.error_code === "trial_pending";
  const differentTarget = target => Boolean(status.head && target && target !== status.head);
  const ready = status.staged_update?.ready === true || (status.available === true && (
    (auto.status === "reboot_pending" && differentTarget(auto.target_head)) ||
    differentTarget(status.manualStagedCommit) ||
    (!("staged_update" in status) && status.legacyReady === true)));
  const hasError = !ready && !waiting && (status.available === false || failed ||
    (status.state && status.state !== "ok" && status.state !== "busy") ||
    !Number.isSafeInteger(behind) || behind < 0);
  const hasUpdates = behind > 0 && !hasError && !waiting && !ready && status.available === true;
  // The installed commit left the upstream history (a force push), so every
  // ordinary fast-forward update fails until the user chooses to follow it.
  const diverged = status.diverged === true && status.available === true && !ready && !waiting && !rebooting;
  // A staged update stays ready to apply by hand when its automatic reboot failed.
  const rebootFailed = auto.status === "reboot_blocked" ||
    (auto.status === "error" && auto.error_code === "reboot_monitor_failed");
  const readyMessage = getUIText("nordic_update_ready", "Update ready · Awaiting reboot");
  const message = rebooting ? getUIText("nordic_update_rebooting", "Restart requested · Waiting for the device")
    : ready ? (rebootFailed ? `${readyMessage} · ${updateFailureMessage({}, auto)}` : readyMessage)
    : waiting ? (trialPending
      ? getUIText("nordic_update_trial_pending", "Confirming the installed update")
      : getUIText("nordic_update_busy", "Update in progress"))
    : diverged ? getUIText("nordic_update_diverged", "Remote history was replaced · Normal update unavailable")
    : hasUpdates ? getUIText("nordic_update_count", "{count} updates available", { count: behind })
    : !hasError && !waiting && status.available === true && behind === 0 ? getUIText("nordic_latest", "Software up to date")
    : updateFailureMessage(status, auto);
  // Other Git jobs and full rebuilds block updates but do not warrant a home alert.
  const updateActive = hasUpdates || ready || rebooting || diverged || updating ||
    jobs.some(job => job?.status === "running" && ["git_pull", "git_sync", "git_force_sync"].includes(job.action));
  return { ready, behind, waiting, hasError, hasUpdates, diverged, rebooting, rebootFailed, message, updateActive };
}

// A finished automatic update that failed (a rejected release, say) is
// history: it does not make an ordinary restart unsafe while the installed
// checkout reads normally and nothing is running.
function onlyPastAutoUpdateFailure(status = {}) {
  return status.auto_update?.status === "error" && !status.request_error &&
    status.available === true && (status.state ?? "ok") === "ok" &&
    Number.isSafeInteger(status.behind) && status.behind >= 0;
}

function clearUpdateRestart(restart) {
  if (restart !== updateRestart) return;
  updateRestart = null;
  clearTimeout(restart.timer);
  restart.controller?.abort();
}

function checkForGitUpdate() {
  if (!manualGitCheckPromise) {
    let detailedErrorShown = false;
    manualGitCheckPromise = refreshGitPullStatus({
      force: true,
      onAutoUpdateError: () => { detailedErrorShown = true; },
    }).then((status) => {
      if (!detailedErrorShown) {
        const view = gitUpdateView(status, updateRestart);
        showAppToast(view.message, { tone: view.hasError && !view.rebooting ? "error" : "hint" });
      }
      return status;
    }).finally(() => {
      manualGitCheckPromise = null;
    });
  }
  return manualGitCheckPromise;
}

async function refreshGitPullStatus(options = {}) {
  if (manualGitCheckPromise) {
    if (!options.localOnly) return manualGitCheckPromise;
    await manualGitCheckPromise;
  }
  const force = options.force === true;
  const ttlMs = Number.isFinite(options.ttlMs) ? options.ttlMs : 60000;
  if (!force && !options.localOnly && gitPullStatusPromise) return gitPullStatusPromise;
  if (!force && hasFreshPageData(gitPullStatusLoadedAt, ttlMs)) return gitPullStatus;

  const revision = ++gitPullStatusRevision;
  const url = `/api/tools/git_status${force ? "?force=1" : ""}`;
  gitPullStatusPromise = getJson(url)
    .then(async (status) => {
      if (status?.available && !("staged_update" in status)) {
        const values = await bulkGet(["UpdateAvailable"]).catch(() => ({}));
        status.legacyReady = ["1", "true"].includes(String(values.UpdateAvailable));
        if (status.head === gitPullStatus?.head) status.manualStagedCommit = gitPullStatus?.manualStagedCommit;
      }
      if (revision !== gitPullStatusRevision) return gitPullStatus;
      gitPullStatus = status || { available: false };
      gitPullStatusLoadedAt = Date.now();
      // Local HEAD and staging information remain usable when remote fetch fails.
      if (updateRestart?.phase === "requested" && status?.head && status.state !== "busy" &&
          (status.head !== updateRestart.from || !gitUpdateView(status).ready)) {
        clearUpdateRestart(updateRestart);
      }
      renderGitPullStatus(gitPullStatus, updateRestart);
      if (handleWebAutoUpdateStatus(gitPullStatus)) options.onAutoUpdateError?.();
      return gitPullStatus;
    })
    .catch((error) => {
      if (revision === gitPullStatusRevision) {
        gitPullStatus = { available: false, request_error: error?.message || "request failed" };
        gitPullStatusLoadedAt = 0;
        renderGitPullStatus(gitPullStatus, updateRestart);
      }
      return gitPullStatus;
    })
    .finally(() => {
      if (revision === gitPullStatusRevision) gitPullStatusPromise = null;
    });
  return gitPullStatusPromise;
}

function startGitPullStatusPolling() {
  if (!gitPullStatusVisibilityBound) {
    gitPullStatusVisibilityBound = true;
    document.addEventListener("visibilitychange", () => {
      if (!document.hidden) refreshGitPullStatus({ force: true, ttlMs: 0 }).catch(() => {});
    });
  }

  if (gitPullStatusTimer) return;
  gitPullStatusTimer = window.setInterval(() => {
    if (!document.hidden) refreshGitPullStatus({ ttlMs: 0 }).catch(() => {});
  }, GIT_PULL_STATUS_CLIENT_INTERVAL_MS);
}

function getToolCommandPreview(action, payload = {}) {
  switch (action) {
    case "shell_cmd": return String(payload.cmd || "").trim() || "command";
    case "git_pull": return "git pull";
    case "git_sync": return "git sync";
    case "git_force_sync": return "git force sync";
    case "git_reset": return `git reset --${payload.mode || "hard"} ${payload.target || "HEAD"}`.trim();
    case "git_checkout": return `git checkout ${payload.branch || ""}`.trim();
    case "git_log": return "git log";
    case "git_branch_list": return "change branch";
    case "git_remote_set": return "change repository";
    case "git_remote_add": return `git remote add/set-url ${payload.name || ""}`.trim();
    case "send_tmux_log": return "capture tmux";
    case "server_tmux_log": return "send tmux";
    case "delete_all_videos": return "delete all videos";
    case "delete_all_logs": return "delete all logs";
    case "rebuild_all": return "rebuild all";
    case "backup_settings": return "backup settings";
    case "reboot": return "reboot";
    case "git_reset_repo_fetch": return "reset repo (fetch)";
    case "git_reset_repo_checkout": return `reset repo (checkout ${payload.branch || "unknown"})`;
    case "reset_calib": return "reset calib";
    default: return action;
  }
}

let toolsMetaStatusText = "";
let toolsMetaInfoText = "";
let toolsMetaInfoDialogText = "";

function getAvailableWebLanguages() {
  const registry = window.CarrotTranslations || {};
  const allowed = window.CARROT_WEB_LANGUAGE_CODES || ["ko", "en", "zh"];
  const rawOrder = Array.isArray(registry.order) ? registry.order : allowed;
  const order = [...new Set([...rawOrder, ...allowed])].filter((lang) => allowed.includes(lang));
  return order
    .map((lang) => {
      const pack = registry.getPack?.(lang) || registry.packs?.[lang] || {};
      const strings = UI_STRINGS?.[lang];
      if (!strings) return null;
      return {
        lang,
        name: pack.name || lang.toUpperCase(),
        nativeName: pack.nativeName || pack.name || lang.toUpperCase(),
        shortName: pack.shortName || lang.toUpperCase(),
      };
    })
    .filter(Boolean);
}

async function openToolsLanguageDialog() {
  const languages = getAvailableWebLanguages();
  const current = languages.find((item) => item.lang === LANG) || languages[0];
  const currentLabel = current?.name || LANG.toUpperCase();
  const selected = await openAppDialog({
    mode: "choice",
    title: getUIText("language", "Language"),
    message: `${getUIText("current_language", "Current language")}: ${currentLabel}`,
    choiceLayout: "list",
    choices: languages.map((item) => ({
      label: item.name,
      value: item.lang,
      selected: item.lang === LANG,
    })),
  });
  if (selected && selected !== LANG && typeof setWebLanguage === "function") {
    await Promise.resolve(setWebLanguage(selected));
  }
}

function parseToolsMetaTimestamp(value) {
  const raw = String(value || "").replace(/['"]/g, "").trim();
  if (!raw) return NaN;

  if (/^\d+$/.test(raw)) {
    const n = Number(raw);
    return raw.length >= 13 ? n : n * 1000;
  }
  const parts = raw.split(" ");
  if (parts.length > 1 && /^\d{10,}$/.test(parts[0])) {
    const n = Number(parts[0]);
    if (Number.isFinite(n)) return n * 1000;
  }
  const ts = Date.parse(raw);
  return Number.isFinite(ts) ? ts : NaN;
}

// Relative "last git pull" label for the tools header. The absolute timestamp
// stays available through formatToolsMetaDateTime (tooltip / device info).
function formatToolsMetaAgo(value) {
  const ts = parseToolsMetaTimestamp(value);
  if (!Number.isFinite(ts)) return "";
  const secs = Math.max(0, Math.floor((Date.now() - ts) / 1000));
  const d = Math.floor(secs / 86400);
  const h = Math.floor((secs % 86400) / 3600);
  const m = Math.floor((secs % 3600) / 60);
  const s = secs % 60;
  if (d > 0) return getUIText("update_ago_days", "{d}d {h}h ago", { d, h });
  if (h > 0) return getUIText("update_ago_hours", "{h}h {m}m ago", { h, m });
  if (m > 0) return getUIText("update_ago_minutes", "{m}m {s}s ago", { m, s });
  if (s > 0) return getUIText("update_ago_seconds", "{s}s ago", { s });
  return getUIText("update_ago_now", "just now");
}

function syncToolsUpdateAgo() {
  const el = document.getElementById("toolsUpdateAgo");
  if (!el) return;
  const ago = formatToolsMetaAgo(toolsMetaLastValues?.GitPullTime);
  el.textContent = ago ? `${getUIText("update_ago_label", "Updated")} ${ago}` : "";
  el.hidden = !ago;
}

function ensureToolsUpdateAgoTicker() {
  if (toolsUpdateAgoTimer) return;
  toolsUpdateAgoTimer = window.setInterval(syncToolsUpdateAgo, 10000);
}

function renderToolsMeta() {
  const meta = document.getElementById("toolsMeta");
  if (!meta) return;
  meta.textContent = "";

  const statusEl = document.createElement("span");
  statusEl.className = "tools-meta__status";
  statusEl.setAttribute("role", "button");
  statusEl.setAttribute("tabindex", "-1");
  statusEl.setAttribute("aria-expanded", document.getElementById("pageTools")?.classList.contains("tools-log-expanded") ? "true" : "false");
  statusEl.setAttribute("aria-label", getUIText("toggle_log_panel", "Expand or collapse log panel"));
  const unreadCount = Math.max(0, Number(window.CarrotToolsNotifications?.unreadCount?.() || 0));
  statusEl.classList.toggle("has-unread", unreadCount > 0);
  statusEl.dataset.unreadCount = unreadCount > 0 ? String(unreadCount) : "";
  const track = document.createElement("span");
  track.className = "tools-meta__statusTrack";
  // Keep the count visible even when the job description needs an ellipsis.
  const progress = toolsMetaStatusText.match(/ · (\d+(?:%|\/\d+))$/);
  track.textContent = progress ? toolsMetaStatusText.slice(0, progress.index) : toolsMetaStatusText || "-";
  track.title = toolsMetaStatusText;
  statusEl.appendChild(track);
  if (progress) {
    const count = document.createElement("span");
    count.className = "tools-meta__progress";
    count.textContent = progress[1];
    statusEl.appendChild(count);
  }
  window.CarrotToolsNotifications?.bindStatusGesture?.(statusEl, {
    setExpanded: setToolsLogExpanded,
  });
  statusEl.addEventListener("click", () => {
    const page = document.getElementById("pageTools");
    setToolsLogExpanded(!page?.classList.contains("tools-log-expanded"));
  });
  const agoEl = document.createElement("span");
  agoEl.id = "toolsUpdateAgo";
  agoEl.className = "tools-meta__update";
  agoEl.title = formatToolsMetaDateTime(toolsMetaLastValues?.GitPullTime) || "";
  meta.appendChild(agoEl);

  meta.appendChild(statusEl);
  syncToolsUpdateAgo();
  if (!meta.dataset.metaTapBound) {
    meta.dataset.metaTapBound = "1";
    meta.addEventListener("click", (event) => {
      if (event.target !== meta) return;
      const page = document.getElementById("pageTools");
      setToolsLogExpanded(!page?.classList.contains("tools-log-expanded"));
    });
  }
  ensureToolsUpdateAgoTicker();
}

function renderToolsShortcuts() {
  const actionRoot = document.getElementById("toolsPrimaryActions");
  actionRoot?.setAttribute("aria-label", getUIText("tools_shortcuts", "Tools shortcuts"));
  setText("toolsLanguageValue", getAvailableWebLanguages().find((item) => item.lang === LANG)?.nativeName);
}

function toolsMetaSet(s) {
  toolsMetaStatusText = String(s || "");
  renderToolsMeta();
}

function buildToolsMetaInfo(values = {}) {
  const branch = String(values.GitBranch || "").trim();
  const commit = String(values.GitCommit || "").trim();
  const dongleId = String(values.DongleId || "").trim();
  const serial = String(values.HardwareSerial || "").trim();
  const parts = [];
  if (branch) parts.push(branch);
  if (commit) parts.push(commit.slice(0, 7));
  if (dongleId) parts.push(dongleId);
  if (serial) parts.push(serial);
  return parts.join("  ·  ");
}

function formatToolsMetaDate(value) {
  let raw = String(value || "").replace(/['"]/g, "").trim();
  if (!raw) return "";

  // Support "1730000000 2024-10-27..."
  const parts = raw.split(" ");
  if (parts.length > 1 && /^\d{10,}$/.test(parts[0])) {
    const d = new Date(parseInt(parts[0], 10) * 1000);
    if (!isNaN(d)) return `${d.getFullYear()}.${String(d.getMonth() + 1).padStart(2, "0")}.${String(d.getDate()).padStart(2, "0")}`;
  }

  const m = raw.match(/^(\d{4})[-./](\d{2})[-./](\d{2})/);
  if (m) return `${m[1]}.${m[2]}.${m[3]}`;
  const ts = Date.parse(raw);
  if (!Number.isFinite(ts)) return "";
  const d = new Date(ts);
  const yyyy = d.getFullYear();
  const mm = String(d.getMonth() + 1).padStart(2, "0");
  const dd = String(d.getDate()).padStart(2, "0");
  return `${yyyy}.${mm}.${dd}`;
}

function formatToolsMetaDateTime(value) {
  const raw = String(value || "").trim();
  if (!raw) return "";

  let ms = NaN;
  if (/^\d+$/.test(raw)) {
    const num = Number(raw);
    if (Number.isFinite(num)) ms = raw.length >= 13 ? num : num * 1000;
  } else {
    ms = Date.parse(raw);
  }
  if (!Number.isFinite(ms)) return "";

  const d = new Date(ms);
  const yyyy = d.getFullYear();
  const mm = String(d.getMonth() + 1).padStart(2, "0");
  const dd = String(d.getDate()).padStart(2, "0");
  const hh = String(d.getHours()).padStart(2, "0");
  const min = String(d.getMinutes()).padStart(2, "0");
  const ss = String(d.getSeconds()).padStart(2, "0");
  return `${yyyy}.${mm}.${dd} ${hh}:${min}:${ss}`;
}

function buildToolsMetaInfoDialog(values = {}) {
  const branch = String(values.GitBranch || "").trim();
  const commit = String(values.GitCommit || "").trim();
  const commitDate = formatToolsMetaDate(values.GitCommitDate);
  const dongleId = String(values.DongleId || "").trim();
  const serial = String(values.HardwareSerial || "").trim();
  const gitPullTime = formatToolsMetaDateTime(values.GitPullTime);
  const labels = {
    branch: getUIText("branch", "Branch"),
    commit: getUIText("commit", "Commit"),
    deviceType: getUIText("device_type", "Device"),
    dongle: getUIText("dongle_id", "Dongle ID"),
    serial: getUIText("serial", "Serial"),
    gitPull: getUIText("recent_update", "Recent update"),
    position: getUIText("position", "Position"),
  };
  const htmlEscape = typeof escapeHtml === "function"
    ? escapeHtml
    : (value) => String(value)
      .replaceAll("&", "&amp;")
      .replaceAll("<", "&lt;")
      .replaceAll(">", "&gt;")
      .replaceAll('"', "&quot;")
      .replaceAll("'", "&#039;");
  const lines = [];
  const remote = String(values.GitRemote || "").trim();
  const shortRemote = remote ? remote.replace(/^https?:\/\/[^/]+\//, "").replace(/\.git$/, "") : "";
  const branchText = branch + (shortRemote ? ` (${shortRemote})` : "");
  if (branchText) lines.push(`<div class="app-dialog__metaLine">${htmlEscape(labels.branch)}: ${htmlEscape(branchText)}</div>`);
  if (commit) {
    const commitText = `${commit.slice(0, 7)}${commitDate ? ` (${commitDate})` : ""}`;
    lines.push(`<div class="app-dialog__metaLine">${htmlEscape(labels.commit)}: ${htmlEscape(commitText)}</div>`);
  }

  if (dongleId) lines.push(`<div class="app-dialog__metaLine">${htmlEscape(labels.dongle)}: ${htmlEscape(dongleId)}</div>`);
  if (serial) lines.push(`<div class="app-dialog__metaLine">${htmlEscape(labels.serial)}: ${htmlEscape(serial)}</div>`);
  const position = String(values.DevicePosition || "").trim();
  lines.push(`<div class="app-dialog__metaLine">${htmlEscape(labels.position)}: ${htmlEscape(position)}</div>`);
  if (gitPullTime) {
    lines.push(`<div class="app-dialog__metaSubtle">${htmlEscape(labels.gitPull)}: ${htmlEscape(gitPullTime)}</div>`);
  }
  return `<div class="app-dialog__metaList" id="toolsMetaListContent">${lines.join("")}</div>`;
}

function buildToolsMetaPlainText(values = {}) {
  const branch = String(values.GitBranch || "").trim();
  const commit = String(values.GitCommit || "").trim();
  const commitDate = formatToolsMetaDate(values.GitCommitDate);
  const dongleId = String(values.DongleId || "").trim();
  const serial = String(values.HardwareSerial || "").trim();
  const gitPullTime = formatToolsMetaDateTime(values.GitPullTime);
  const remote = String(values.GitRemote || "").trim();
  const shortRemote = remote ? remote.replace(/^https?:\/\/[^/]+\//, "").replace(/\.git$/, "") : "";
  const branchText = branch + (shortRemote ? ` (${shortRemote})` : "");
  const position = String(values.DevicePosition || "").trim();
  const lines = [];
  if (branchText) lines.push(`Branch: ${branchText}`);
  if (commit) lines.push(`Commit: ${commit.slice(0, 7)}${commitDate ? ` (${commitDate})` : ""}`);
  if (dongleId) lines.push(`DongleID: ${dongleId}`);
  if (serial) lines.push(`Serial: ${serial}`);
  if (position) lines.push(`Position: ${position}`);
  if (gitPullTime) lines.push(`Updated: ${gitPullTime}`);
  return lines.join("\n");
}

function syncToolsMetaStatusLocale() {
  const current = String(toolsMetaStatusText || "").trim();
  if (!current) return;

  const langOrder = window.CarrotTranslations?.order || ["ko", "en", "zh"];
  const readyVariants = langOrder
    .map((langKey) => UI_STRINGS[langKey]?.ready || "Ready")
    .filter(Boolean);
  if (readyVariants.includes(current)) {
    toolsMetaStatusText = getUIText("ready", "Ready");
  }
}

function rerenderPageLangUi() {
  renderGitPullStatus(gitPullStatus || {}, updateRestart);
  syncToolsMetaStatusLocale();
  renderToolsMeta();
  renderToolsShortcuts();
  globalThis.CarrotEgpuModel?.render?.();
  refreshToolsMetaInfo().catch(() => {});
  if (CURRENT_PAGE === "logs") {
    globalThis.CarrotLogsRuntime?.dashcam.render?.({ animate: false });
    globalThis.CarrotLogsRuntime?.screenrecord.render?.({ animate: false });
  }

  const terminalMetaEl = document.getElementById("terminalMeta");
  if (!terminalMetaEl) return;

  const current = String(terminalMetaEl.textContent || "").trim();
  const terminalStates = [
    ["connecting", "connecting..."],
    ["connected", "connected"],
    ["reconnecting", "reconnecting..."],
    ["terminal_ready", "tmux ready"],
    ["terminal_disconnected", "disconnected"],
    ["terminal_unavailable", "terminal unavailable"],
    ["terminal_offline", "terminal offline"],
  ];

  const langOrder = window.CarrotTranslations?.order || ["ko", "en", "zh"];
  for (const [key, fallback] of terminalStates) {
    const variants = langOrder
      .map((langKey) => UI_STRINGS[langKey]?.[key] || fallback)
      .filter(Boolean);
    if (variants.includes(current)) {
      terminalMetaEl.textContent = getUIText(key, fallback);
      break;
    }
  }
}

async function refreshToolsMetaInfo(options = {}) {
  const force = options.force === true;
  const silent = options.silent === true;
  const ttlMs = Number.isFinite(options.ttlMs) ? options.ttlMs : PAGE_DATA_TTL_MS;
  if (typeof bulkGet !== "function") return;
  if (!force && toolsMetaLoadPromise) return toolsMetaLoadPromise;
  if (!force && hasFreshPageData(toolsMetaLoadedAt, ttlMs)) {
    if (!silent || CURRENT_PAGE === "tools") renderToolsMeta();
    return {
      text: toolsMetaInfoText,
      dialog: toolsMetaInfoDialogText,
    };
  }

  toolsMetaLoadPromise = (async () => {
    const values = await bulkGet(["GitBranch", "GitCommit", "GitCommitDate", "GitRemote", "DeviceType", "DongleId", "HardwareSerial", "GitPullTime", "DevicePosition"]);
    toolsMetaInfoText = buildToolsMetaInfo(values);
    toolsMetaInfoDialogText = buildToolsMetaInfoDialog(values);
    toolsMetaLoadedAt = Date.now();
    toolsMetaLastValues = values;
    if (!silent || CURRENT_PAGE === "tools") renderToolsMeta();
    return values;
  })().finally(() => {
    toolsMetaLoadPromise = null;
  });

  return toolsMetaLoadPromise;
}

async function syncDeviceLanguageOnce() {
  if (typeof bulkGet !== "function" || typeof setParam !== "function") return;
  try {
    const SYNC_KEY = "carrot_device_lang_synced";
    if (localStorage.getItem(SYNC_KEY) === "1") return;

    const values = await bulkGet(["LanguageSetting"]);
    const currentLang = String(values["LanguageSetting"] || "").trim();

    // Map browser language → web language code (ko/en/zh only)
    const browserLang = (navigator.language || navigator.userLanguage || "en").toLowerCase();
    const webLang = normalizeLangCode(browserLang); // returns "ko" | "en" | "zh" | ""

    // Map web language → device language code
    const WEB_TO_DEVICE = { ko: "main_ko", en: "main_en", zh: "main_zh-CHS" };
    if (browserLang.startsWith("zh") && (browserLang.includes("tw") || browserLang.includes("hk"))) {
      WEB_TO_DEVICE.zh = "main_zh-CHT";
    }

    // Only sync if browser language has BOTH a web pack AND a device translation
    const deviceCodes = (window.CarrotDeviceLanguageOptions || []).map((o) => o.code);
    let targetParam = "main_en"; // default fallback
    if (webLang && WEB_TO_DEVICE[webLang] && deviceCodes.includes(WEB_TO_DEVICE[webLang])) {
      targetParam = WEB_TO_DEVICE[webLang];
    }

    if (currentLang !== targetParam) {
      await setParam("LanguageSetting", targetParam);
      localStorage.setItem(SYNC_KEY, "1");
      // show notification after a short delay so the page finishes loading
      setTimeout(() => {
        openAppDialog({
          mode: "alert",
          title: getUIText("device_lang", "Device Language"),
          message: getUIText("device_lang_changed", "Device language has been changed.\nPlease reboot the device to apply."),
        });
      }, 800);
      return;
    }
    localStorage.setItem(SYNC_KEY, "1");
  } catch (e) {
    console.log("Language sync failed:", e);
  }
}

function runUiWarmup() {
  return Promise.allSettled([
    loadCurrentCar({ resetRetry: false, ttlMs: PAGE_DATA_TTL_MS }),
    loadRecordState({ ttlMs: PAGE_DATA_TTL_MS }),
    refreshToolsMetaInfo({ silent: true, ttlMs: PAGE_DATA_TTL_MS }),
    refreshGitPullStatus({ ttlMs: 600000 }),
    typeof updateQuickLink === "function" ? updateQuickLink({ silent: true, ttlMs: PAGE_DATA_TTL_MS }) : Promise.resolve(),
    ensureCarsLoaded(),
  ]);
}

function scheduleUiWarmup(delay = 140) {
  if (uiWarmupTimer) return;
  uiWarmupTimer = window.setTimeout(() => {
    uiWarmupTimer = null;
    requestIdleTask(() => {
      runUiWarmup().catch(() => {});
    });
  }, Math.max(0, delay));
}

if (document.readyState === "complete") {
  scheduleUiWarmup(120);
  startGitPullStatusPolling();
} else {
  window.addEventListener("load", () => {
    scheduleUiWarmup(120);
    startGitPullStatusPolling();
  }, { once: true });
}

function toolsProgressSet(percent = null, opts = {}) {
  const host = document.getElementById("toolsProgress");
  const bar = document.getElementById("toolsProgressBar");
  if (!host || !bar) return;

  const active = opts.active !== false;
  const indeterminate = Boolean(opts.indeterminate);
  document.getElementById("toolsMeta").hidden = !active;
  if (!active) {
    host.hidden = true;
    host.setAttribute("aria-hidden", "true");
    host.classList.remove("is-indeterminate");
    bar.style.width = "0%";
    return;
  }

  host.hidden = false;
  host.setAttribute("aria-hidden", "false");
  host.classList.toggle("is-indeterminate", indeterminate);

  const hasPercent = Number.isFinite(percent);
  const safePercent = hasPercent ? Math.max(0, Math.min(100, Number(percent))) : 0;
  bar.style.width = `${safePercent}%`;
}

let activeToolRunToken = 0;
let toolsRunQueueTail = Promise.resolve();
let toolsRunQueueLength = 0;

function updateToolsRunningState(labels, snapshot) {
  const raw = String(snapshot?.message || labels.running || "");
  const message = window.CarrotToolsNotifications?.installProgressText?.(raw) || raw;
  const stepCurrent = Number(snapshot?.step_current || 0);
  const stepTotal = Number(snapshot?.step_total || 0);
  const progressValue = Number(snapshot?.progress);
  const hasProgress = Number.isFinite(progressValue) && progressValue > 0;

  let metaText = message || labels.running;
  if (hasProgress) {
    metaText = `${metaText} · ${Math.round(progressValue)}%`;
  } else if (stepTotal > 1 && stepCurrent > 0) {
    metaText = `${metaText} · ${stepCurrent}/${stepTotal}`;
  }

  toolsMetaSet(metaText);
  toolsProgressSet(hasProgress ? progressValue : null, {
    active: true,
    indeterminate: !hasProgress,
  });
}

async function runTool(action, payload, options) {
  const queuedAhead = toolsRunQueueLength;
  toolsRunQueueLength += 1;
  const runQueued = async () => {
    try {
      options?.signal?.throwIfAborted();
      if (queuedAhead > 0) {
        const commandPreview = getToolCommandPreview(action, payload || {});
        toolsMetaSet(getUIText("tool_queued", "Queued..."));
        toolsLogNotice(getUIText("tool_queued_detail", "Queued: {command}", { command: commandPreview }), { label: "queue" });
      }
      return await runToolNow(action, payload, options);
    } finally {
      toolsRunQueueLength = Math.max(0, toolsRunQueueLength - 1);
    }
  };
  const queuedRun = toolsRunQueueTail.catch(() => {}).then(runQueued);
  toolsRunQueueTail = queuedRun.catch(() => {});
  return queuedRun;
}

// The phone sleeping, switching apps or losing the hotspot ends one poll, not
// the job: the device keeps working, so ask again by job id for this long.
const TOOL_JOB_RECONNECT_LIMIT_MS = 30 * 60 * 1000;
const TOOL_JOB_RECONNECT_PAUSE_MS = 2000;

function isToolJobConnectionLoss(error) {
  const status = Number(error?.status || 0);
  return !status || status === 408 || status === 429 || status >= 500;
}

async function runToolNow(action, payload, { signal, onStarted } = {}) {
  signal?.throwIfAborted();
  const labels = getActionLabel(action);
  const runToken = ++activeToolRunToken;
  const commandPreview = getToolCommandPreview(action, payload || {});
  const activityId = typeof beginAppActivity === "function"
    ? beginAppActivity("tools", labels.running || commandPreview)
    : null;

  try {
    toolsMetaSet(labels.running);
    toolsProgressSet(null, { active: true, indeterminate: true });

    const started = await postJson("/api/tools/start", { action, ...(payload || {}) }, { signal });
    signal?.throwIfAborted();
    const jobId = started.job_id;
    if (onStarted) {
      if (!jobId) throw new Error(labels.failed);
      onStarted();
    }
    const now = Date.now() / 1000;
    upsertToolNotificationJob({
      id: jobId,
      action,
      payload: payload || {},
      status: "running",
      log: "",
      progress: 0,
      message: labels.running,
      created_at: now,
      updated_at: now,
    });
    renderToolsOut();
    pulseToolsLogPanel();
    let snapshot = null;
    let lostSince = 0;

    while (runToken === activeToolRunToken) {
      signal?.throwIfAborted();
      try {
        snapshot = await getJson(`/api/tools/job?id=${encodeURIComponent(jobId)}`, { signal });
      } catch (error) {
        if (signal?.aborted || !isToolJobConnectionLoss(error)) throw error;
        lostSince ||= Date.now();
        if (Date.now() - lostSince > TOOL_JOB_RECONNECT_LIMIT_MS) throw error;
        toolsMetaSet(getUIText("tool_job_reconnecting", "Connection to the device was lost. The device keeps working; reconnecting..."));
        await waitMs(TOOL_JOB_RECONNECT_PAUSE_MS);
        continue;
      }
      lostSince = 0;
      upsertToolNotificationJob(snapshot);
      renderToolsOut();
      pulseToolsLogPanel();

      if (!snapshot.done) {
        updateToolsRunningState(labels, snapshot);
        await waitMs(320);
        continue;
      }

      const result = snapshot.result || snapshot;
      if (!result.ok) {
        const errMsg = friendlyError(result) || result.error || snapshot.error || labels.failed;
        const reason = window.CarrotToolsNotifications?.stageFailureLine?.(snapshot) || "";
        toolsMetaSet(reason ? `${labels.failed}: ${reason}` : labels.failed);
        toolsProgressSet(null, { active: false });
        refreshToolsNotificationJobs().catch(() => {});
        throw new Error(errMsg, { cause: result });
      }

      const installed = window.CarrotToolsNotifications?.installSummaryText?.(snapshot) || "";
      toolsMetaSet(installed ? `${labels.done} · ${installed}` : labels.done);
      toolsProgressSet(100, { active: true, indeterminate: false });
      refreshToolsNotificationJobs().catch(() => {});
      window.setTimeout(() => {
        if (activeToolRunToken === runToken) toolsProgressSet(null, { active: false });
      }, 900);
      return result;
    }

    throw new DOMException("tool run cancelled", "AbortError");
  } finally {
    if (signal?.aborted) toolsProgressSet(null, { active: false });
    if (activityId && typeof endAppActivity === "function") endAppActivity(activityId);
  }
}

function didGitPullUpdate(result, head) {
  return result?.ok !== false && (result?.staged === true || result?.reboot_required === true) &&
    Boolean(head && result.staged_commit && result.staged_commit !== head);
}

function showManualStagedUpdate(result, originalHead) {
  const head = gitPullStatus?.head || originalHead;
  if (!didGitPullUpdate(result, head)) return false;
  ++gitPullStatusRevision;
  gitPullStatusPromise = null;
  gitPullStatus = { ...gitPullStatus, head, available: true, manualStagedCommit: result.staged_commit };
  renderGitPullStatus(gitPullStatus, updateRestart);
  return true;
}

async function confirmText(msg, placeholder = "") {
  const v = await appPrompt(msg, {
    title: UI_STRINGS[LANG].input_title || "Input",
    defaultValue: placeholder,
    placeholder,
  });
  if (v === null) return null;
  return String(v).trim();
}

function showDeleteResult(result) {
  const text = getUIText(result?.summary_key, "", result?.summary_vars);
  if (!text) return;
  toolsMetaSet(text);
  showAppToast(text, { tone: Number(result.skipped || 0) > 0 ? "info" : "success" });
}

function showError(action, error) {
  const labels = getActionLabel(action);
  const title = labels.failed;
  const msg = (typeof error === "object" && error.message) ? error.message : String(error);
  toolsMetaSet(title);
  toolsProgressSet(null, { active: false });
  const hasServerFailure = toolsNotificationJobs.some((job) => (
    String(job?.action || "") === String(action || "") &&
    String(job?.status || "") === "failed" &&
    Date.now() / 1000 - toolJobTimestamp(job) < 30
  ));
  if (hasServerFailure) {
    renderToolsOut();
    pulseToolsLogPanel();
    return;
  }
  toolsLogNotice(msg, { label: action, meta: false });
}

function initToolsPage() {
  const bindOnce = (id, fn) => {
    const el = document.getElementById(id);
    if (!el || el.dataset.bound === "1") return;
    el.dataset.bound = "1";
    el.onclick = fn;
  };

  const bindNodeOnce = (node, key, fn, eventName = "click") => {
    if (!node || node.dataset[key] === "1") return;
    node.dataset[key] = "1";
    node.addEventListener(eventName, fn);
  };

  const initToolsGroups = () => {
    const groups = Array.from(document.querySelectorAll("#pageTools .tools-group"));
    const applyToolsStagger = () => {
      const items = Array.from(document.querySelectorAll(
        "#pageTools .tools-scroll-stack > .row-wrap:first-child, #pageTools .tools-group, #pageTools .tools-group.is-open .tools-group__bodyInner > *"
      )).filter((node) => !node.hidden && !node.classList.contains("hidden"));
      items.forEach((node, index) => {
        node.classList.add("ui-stagger-item");
        node.style.setProperty("--i", String(index));
      });
    };

    groups.forEach((group) => {
      const toggle = group.querySelector(".tools-group__toggle");
      const body = group.querySelector(".tools-group__body");
      if (!toggle || !body) return;

      const groupName = group.dataset.toolsGroup;
      const shouldOpen = localStorage.getItem("tools_group_nordic_" + groupName) === "true";

      // Open/close is driven by the .is-open class so the body can animate its
      // height (grid-template-rows 1fr↔0fr). Using `hidden` (display:none) would
      // break the transition, so it is no longer toggled here.
      group.classList.toggle("is-open", shouldOpen);
      body.inert = !shouldOpen;
      toggle.setAttribute("aria-expanded", shouldOpen ? "true" : "false");

      bindNodeOnce(toggle, "toolsGroupToggle", () => {
        const nextOpen = !group.classList.contains("is-open");
        // One-shot fold (same pattern as the settings profile section): reset
        // motion state, commit a baseline reflow, flip the static state, then
        // play the motion class and clear it after the run for a clean finish.
        group.classList.remove("is-expanding", "is-collapsing");
        if (group.__toolsGroupMotionTimer) clearTimeout(group.__toolsGroupMotionTimer);
        void group.offsetWidth;
        group.classList.toggle("is-open", nextOpen);
        body.inert = !nextOpen;
        group.classList.add(nextOpen ? "is-expanding" : "is-collapsing");
        toggle.setAttribute("aria-expanded", nextOpen ? "true" : "false");
        localStorage.setItem("tools_group_nordic_" + groupName, nextOpen ? "true" : "false");
        group.__toolsGroupMotionTimer = window.setTimeout(() => {
          group.classList.remove("is-expanding", "is-collapsing");
          group.__toolsGroupMotionTimer = null;
        }, 280);
      });
    });
    applyToolsStagger();
  };

  const initToolsLogPanel = () => {
    bindToolsLogHistoryDismiss();
    const out = document.getElementById("toolsOut");
    if (out && out.dataset.toolsLogBound !== "1") {
      out.dataset.toolsLogBound = "1";
      out.setAttribute("aria-expanded", "false");
    }

    const dock = document.querySelector("#pageTools .tools-console-dock");
    if (dock && dock.dataset.toolsLogDismissBound !== "1") {
      dock.dataset.toolsLogDismissBound = "1";
      dock.addEventListener("click", (event) => {
        if (event.target === dock) setToolsLogExpanded(false);
      });
    }
    window.CarrotToolsNotifications?.bindPanelDrag?.(dock, {
      setExpanded: setToolsLogExpanded,
    });

    if (document.body?.dataset.toolsLogEscBound !== "1") {
      document.body.dataset.toolsLogEscBound = "1";
      document.addEventListener("keydown", (event) => {
        if (event.key === "Escape") setToolsLogExpanded(false);
      });
      // Capture phase: opening a row rebuilds the list and detaches the click target.
      document.addEventListener("click", (event) => {
        if (isToolsPortraitMode() || !document.getElementById("pageTools")?.classList.contains("tools-log-expanded")) return;
        if (event.target.closest?.("#pageTools > .tools-console-dock, #btnToolsNotifications, .fold-bell, #toolsMeta")) return;
        setToolsLogExpanded(false);
      }, true);
    }
    renderToolsOut();
    refreshToolsNotificationJobs().catch(() => {});
  };

  const runSystemCommand = async () => {
    const inp = document.getElementById("sysCmdInput");
    const cmd = (inp?.value || "").trim();
    if (!cmd) return;

    try {
      await runTool("shell_cmd", { cmd });
    } catch (e) {
      showError("shell_cmd", e);
    }
  };

  toolsMetaSet(getUIText("ready", "Ready"));
  renderToolsShortcuts();
  toolsProgressSet(null, { active: false });
  refreshToolsMetaInfo().catch(() => {});
  refreshGitPullStatus({ force: true }).catch(() => {});
  initToolsGroups();
  initToolsLogPanel();
  globalThis.CarrotEgpuModel?.init?.();

  bindOnce("btnToolsCarSelect", () => {
    if (typeof window.openCarPickerFlow === "function") window.openCarPickerFlow();
    else if (typeof showPage === "function") showPage("car", true);
  });

  bindOnce("btnToolsLanguage", () => {
    openToolsLanguageDialog().catch((e) => showError("language", e));
  });

  bindOnce("btnToolsWebSettings", () => {
    if (typeof openWebSettingsDialog === "function") openWebSettingsDialog();
  });
  bindOnce("btnToolsAssistant", openAssistantDialog);

  bindOnce("btnToolsNotifications", () => setToolsLogExpanded(
    !document.getElementById("pageTools")?.classList.contains("tools-log-expanded")
  ));
  bindOnce("toolsNotificationsBackdrop", () => setToolsLogExpanded(false));

  bindOnce("btnDeviceInfo", async () => {
    let values = toolsMetaLastValues || {};
    try {
      if (!toolsMetaLastValues && !toolsMetaLoadPromise) {
        await refreshToolsMetaInfo({ ttlMs: 3600000 });
      }
      values = toolsMetaLoadPromise ? await toolsMetaLoadPromise : toolsMetaLastValues || {};
    } catch (e) {}
    const legacy = legacyToolsDeviceInfo(values);
    let info = legacy;
    try {
      const payload = await getJson("/api/tools/device_info");
      if (payload?.ok && payload.info) info = payload.info;
    } catch (e) {}
    const dialog = buildToolsDeviceInfoDialog(info);
    appAlert("", {
      title: dialog.title,
      html: true,
      messageHtml: dialog.html,
      copyText: dialog.supportCopyText,
      copyLabel: getUIText("copy", "Copy"),
      hideTitle: true,
      dialogLabel: dialog.title,
      variant: "tools-device-info",
    });
    bindToolsDeviceInfoCopy(document, dialog.imeiCopyText);
    void loadStorage(document, getJson);
  });

  bindOnce("btnGitPull", async () => {
    try {
      const originalHead = gitPullStatus?.head;
      const result = await runTool("git_pull");
      showManualStagedUpdate(result, originalHead);
      await Promise.all([refreshToolsMetaInfo(), refreshGitPullStatus({ ttlMs: 0 })]);
    } catch (e) {
      showError("git_pull", e);
    }
  });

  bindOnce("btnUpdateReboot", async () => {
    if (updateRestart) return;
    const restart = { phase: "validating" };
    updateRestart = restart;
    renderGitPullStatus(gitPullStatus || {}, restart);
    try {
      const before = await refreshGitPullStatus({ ttlMs: 0, localOnly: true });
      const activationTarget = status => status.staged_update
        ? status.staged_update.ready === true && status.staged_update.target_commit
        : gitUpdateView(status).ready && (status.manualStagedCommit || status.auto_update?.target_head || status.head);
      const target = activationTarget(before);
      if (!target || gitUpdateView(before).waiting) return;
      restart.phase = "confirming";
      renderGitPullStatus(before, updateRestart);
      const versions = [before.staged_update?.from_commit || before.head, target]
        .filter(Boolean).map(commit => commit.slice(0, 8)).join(" → ");
      const prompt = getUIText("hybrid_update_apply_prompt",
        "Restart and apply version {version}?", { version: target.slice(0, 8) });
      const approved = await appConfirm(`${versions}\n${prompt}`, {
        title: getUIText("hybrid_update_confirm", "Confirm restart"), confirmDanger: true,
      });
      if (!approved) return;
      const current = await refreshGitPullStatus({ ttlMs: 0, localOnly: true });
      if (activationTarget(current) !== target || gitUpdateView(current).waiting) {
        showAppToast(getUIText("hybrid_update_changed", "Update status changed. Check again."), { tone: "error" });
        return;
      }
      restart.phase = "requested";
      restart.from = current.head || current.staged_update?.from_commit;
      restart.controller = new AbortController();
      restart.timer = setTimeout(() => {
        if (updateRestart !== restart) return;
        clearUpdateRestart(restart);
        renderGitPullStatus(gitPullStatus || {}, updateRestart);
        showError("reboot", new Error(getUIText("nordic_update_restart_timeout",
          "Restart was not confirmed. Check the device status before retrying.")));
      }, UPDATE_RESTART_TIMEOUT_MS);
      renderGitPullStatus(current, restart);
      await runTool("reboot", undefined, {
        signal: restart.controller.signal,
        onStarted: () => { restart.started = true; },
      });
    } catch (error) {
      if (updateRestart !== restart) return;
      // After receiving a job ID, losing the poll or its job record can mean
      // the device is already restarting. Startup failures never reach this state.
      const awaitingReconnect = restart.started && error.cause?.ok !== false &&
        error.name !== "AbortError" && (error.status === 404 || isToolJobConnectionLoss(error));
      if (!awaitingReconnect) {
        clearUpdateRestart(restart);
        showError("reboot", error);
      }
    } finally {
      if (updateRestart === restart && restart.phase !== "requested") clearUpdateRestart(restart);
      renderGitPullStatus(gitPullStatus || {}, updateRestart);
    }
  });

  bindOnce("btnGitForceSync", async () => {
    const approved = await appConfirm(getUIText("git_force_sync_confirm",
      "Force sync to the latest remote history and reboot. Continue?"), {
      title: getUIText("git_force_sync_title", "Force sync"), confirmDanger: true,
    });
    if (!approved) return;
    try {
      await runTool("git_force_sync");
    } catch (e) {
      showError("git_force_sync", e);
    }
    await refreshGitPullStatus({ ttlMs: 0 });
  });

  bindOnce("btnGitSync", async () => {
    if (!await appConfirm(UI_STRINGS[LANG].git_sync_confirm || "Run git sync?", { title: "git sync" })) return;
    try {
      await runTool("git_sync");
      await refreshGitPullStatus({ force: true });
    } catch (e) {
      showError("git_sync", e);
    }
  });

  async function runGitResetMode(mode) {
    const safeMode = String(mode || "hard").trim().toLowerCase();
    const title = `git reset --${safeMode}`;
    const message = UI_STRINGS[LANG].git_reset_confirm || "Run git reset?";
    if (!await appConfirm(`${message}\n\nHEAD`, { title })) return;
    try {
      await runTool("git_reset", { mode: safeMode, target: "HEAD" });
    } catch (e) {
      showError("git_reset", e);
    }
  }

  bindOnce("btnGitReset", async () => {
    const mode = await openAppDialog({
      mode: "choice",
      title: "git reset",
      message: getUIText("git_reset_head_prompt", "Select reset mode based on HEAD."),
      cancelLabel: UI_STRINGS[LANG].cancel || "Cancel",
      choices: [
        { label: "reset hard", value: "hard", danger: true },
        { label: "reset mixed", value: "mixed" },
        { label: "reset soft", value: "soft" },
      ],
    });
    if (!mode) return;
    await runGitResetMode(mode);
  });

  bindOnce("btnGitBranch", async () => {
    await loadBranchesAndShow();
  });

  bindOnce("btnGitLog", async () => {
    try {
      // 1. 터미널 출력
      await runTool("git_log", { count: 20 });

      // 2. 팝업 UI 표시를 위한 데이터 다시 로드
      const res = await postJson("/api/tools", { action: "git_log", count: 20 });
      if (!res.ok) throw new Error(res.error || "Failed to load git log");
      const commits = res.commits || [];
      const currentCommit = res.current_commit || "";
      if (!commits.length) {
        toolsLogNotice("No commits found", { label: "git_log" });
        return;
      }

      const selected = await openAppDialog({
        mode: "choice",
        title: "git log",
        message: getUIText("git_log_checkout_prompt", "Select commit to checkout"),
        cancelLabel: UI_STRINGS[LANG].cancel || "Cancel",
        choices: commits.map(c => {
          const isCurrent = currentCommit && c.hash.startsWith(currentCommit);
          const badgeHtml = isCurrent
            ? ` <span class="app-branch-picker__badge">${getUIText("branch_current", "Current")}</span>`
            : "";
          return {
            labelHtml: `<span class="app-branch-picker__label"><span style="color:var(--md-success);font-weight:700;font-family:monospace;margin-right:8px;">${escapeHtml(c.hash)}</span>${escapeHtml(c.message)}</span>${badgeHtml}`,
            value: c.hash,
            className: isCurrent ? "is-current" : "",
          };
        }),
      });
      if (!selected) return;

      const confirmMsg = `${getUIText("git_log_checkout_confirm", "Checkout this commit?")}\n\n${selected}`;
      if (!await appConfirm(confirmMsg, { title: "git checkout" })) return;

      const resetRes = await postJson("/api/tools", { action: "git_reset", mode: "hard", target: selected });
      if (!resetRes.ok) throw new Error(resetRes.error || "Reset failed");
      
      toolsLogNotice(getUIText("git_log_checkout_done", "Checkout complete"), { label: "git_log" });
      await refreshToolsMetaInfo();
      await refreshGitPullStatus({ force: true });
    } catch (e) {
      showError("git_log", e);
    }
  });

  bindOnce("btnGitResetRepo", async () => {
    const title = getUIText("git_reset_repo_title", "Reset Repository");
    const msg = getUIText(
      "git_reset_repo_confirm",
      "Choose a branch from the currently configured origin to reset to.\nAll local changes will be lost. Proceed?"
    );
    
    if (!await appConfirm(msg, { title, danger: true })) return;

    try {
      // Phase 1: fetch remote and get branch list
      const fetchResult = await runTool("git_reset_repo_fetch");
      const branches = fetchResult.branches || [];
      if (!branches.length) {
        toolsLogNotice(getUIText("git_reset_repo_no_branches", "No branches found"), { label: "git_reset_repo" });
        return;
      }

      // Phase 2: let user pick a branch
      const selected = await openAppDialog({
        mode: "choice",
        title: getUIText("branch_select", "Select Branch"),
        message: getUIText("git_reset_repo_branch_message", "Select branch to reset to"),
        cancelLabel: UI_STRINGS[LANG].cancel || "Cancel",
        choices: branches.map(b => ({ label: b, value: b })),
      });
      if (!selected) return;

      // Phase 3: checkout selected branch
      await runTool("git_reset_repo_checkout", { branch: selected });
      toolsLogNotice(getUIText("git_reset_repo_done", "Reset to '{branch}' complete", { branch: selected }), { label: "git_reset_repo" });
      await refreshToolsMetaInfo();
      await refreshGitPullStatus({ force: true });

      if (await appConfirm(UI_STRINGS[LANG].confirm_reboot || "Reboot now?", {
        title: UI_STRINGS[LANG].reboot || "Reboot",
      })) {
        await runTool("reboot");
      }
    } catch (e) {
      showError("git_reset_repo", e);
    }
  });

  bindOnce("btnResetCalib", async () => {
    const title = getUIText("reset_calib_title", "ReCalibration");
    const msg = getUIText("reset_calib_confirm", "Are you sure you want to reset calibration?\nDevice will reboot automatically.");
    if (!await appConfirm(msg, { title })) return;
    try {
      await runTool("reset_calib");
    } catch (e) {
      showError("reset_calib", e);
    }
  });

  bindOnce("btnDeviceLang", async () => {
    const choices = (window.CarrotDeviceLanguageOptions || [])
      .map((lang) => ({ label: lang.name, value: lang.code }));
    const val = await openAppDialog({
      mode: "choice",
      title: getUIText("device_lang", "Device Language"),
      message: getUIText("device_lang_select_prompt", "Select language for the device UI"),
      cancelLabel: UI_STRINGS[LANG]?.cancel || "Cancel",
      choices
    });
    if (!val) return;
    try {
      await setParam("LanguageSetting", val);
      if (typeof setWebLanguage === "function") {
        setWebLanguage(val, { persist: true });
      }
      const rebootMsg = getUIText("setting_changed_reboot", "Setting changed. Reboot now?");
      if (await appConfirm(rebootMsg, { title: getUIText("reboot", "Reboot") })) {
        await runTool("reboot");
      }
    } catch (e) {
      showError("shell_cmd", e);
    }
  });


  bindOnce("btnSendTmuxLog", async () => {
    try {
      const j = await runTool("send_tmux_log");
      if (j.file) {
        window.location.href = j.file;
      }
    } catch (e) {
      showError("send_tmux_log", e);
    }
  });

  bindOnce("btnSendTmuxServerLog", async () => {
    try {
      const j = await runTool("server_tmux_log");
      if (j.file) {
        window.location.href = j.file;
      }
    } catch (e) {
      showError("server_tmux_log", e);
    }
  });

  bindOnce("btnDeleteVideos", async () => {
    if (!await appConfirm(UI_STRINGS[LANG].delete_videos_confirm || "Delete ALL videos?", { title: "delete videos" })) return;
    try {
      showDeleteResult(await runTool("delete_all_videos"));
    } catch (e) {
      showError("delete_all_videos", e);
    }
  });

  bindOnce("btnDeleteLogs", async () => {
    if (!await appConfirm(UI_STRINGS[LANG].delete_logs_confirm || "Delete ALL logs?", { title: "delete logs" })) return;
    try {
      showDeleteResult(await runTool("delete_all_logs"));
    } catch (e) {
      showError("delete_all_logs", e);
    }
  });

  bindOnce("btnRebuildAll", async () => {
    if (!await appConfirm(UI_STRINGS[LANG].rebuild_confirm || "Rebuild all?", { title: "Rebuild All" })) return;
    try {
      await runTool("rebuild_all");
    } catch (e) {
      showError("rebuild_all", e);
    }
  });

  bindOnce("btnBackupSettings", async () => {
    try {
      const j = await runTool("backup_settings");
      if (j.file) window.location.href = j.file;
    } catch (e) {
      showError("backup_settings", e);
    }
  });

  bindOnce("btnRestoreSettings", async () => {
    const inp = document.createElement("input");
    inp.type = "file";
    inp.accept = "application/json,text/plain,*/*";
    inp.style.display = "none";

    inp.onchange = async () => {
      if (!inp.files || !inp.files[0]) return;

      if (!await appConfirm(UI_STRINGS[LANG].restore_confirm || "Restore settings from file?", {
        title: UI_STRINGS[LANG].restore || "Restore",
      })) {
        return;
      }

      let activityId = null;
      try {
        const labels = getActionLabel("backup_settings");
        activityId = typeof beginAppActivity === "function"
          ? beginAppActivity("tools", labels.running || "restore settings")
          : null;
        toolsMetaSet(labels.running);
        toolsLogNotice(labels.running || "Restore settings", { label: "restore settings", clearProgress: false });
        toolsProgressSet(null, { active: true, indeterminate: true });

        const fd = new FormData();
        fd.append("file", inp.files[0]);

        const j = await requestJson("/api/params_restore", { method: "POST", body: fd });

        toolsMetaSet(labels.done);
        toolsProgressSet(100, { active: true, indeterminate: false });
        toolsLogNotice(JSON.stringify(j.result, null, 2), { label: "restore settings", meta: false, clearProgress: false });
        if (activityId && typeof endAppActivity === "function") {
          endAppActivity(activityId);
          activityId = null;
        }
        await showUnsavedSettings(j.result);

        if (await appConfirm(UI_STRINGS[LANG].restore_done_reboot || "Restore done.\nReboot now?", {
          title: UI_STRINGS[LANG].reboot || "Reboot",
        })) {
          await runTool("reboot");
        }
      } catch (e) {
        showError("backup_settings", e);
        await showUnsavedSettings(e?.payload?.result);
      } finally {
        if (activityId && typeof endAppActivity === "function") endAppActivity(activityId);
        window.setTimeout(() => toolsProgressSet(null, { active: false }), 900);
        inp.remove();
      }
    };

    document.body.appendChild(inp);
    inp.click();
  });

  function getAllSettingNames(settingsObj) {
    if (!settingsObj || !settingsObj.items_by_group) return [];
    const names = [];
    Object.values(settingsObj.items_by_group).forEach(list => {
      list.forEach(item => names.push(item.name));
    });
    return names;
  }

  async function buildSettingsJsonText() {
    if (!SETTINGS || !SETTINGS.items_by_group) {
      const j = await getJson("/api/settings");
      if (j.ok) SETTINGS = j;
    }
    if (!SETTINGS || !SETTINGS.items_by_group) {
      return { text: "", count: 0 };
    }
    const allNames = getAllSettingNames(SETTINGS);
    const values = await bulkGet(allNames);
    const orderedValues = {};
    allNames.forEach((name) => {
      orderedValues[name] = values[name] ?? "";
    });
    return {
      text: JSON.stringify(orderedValues, null, 2),
      count: allNames.length,
    };
  }

  bindOnce("btnCopySettings", async () => {
    try {
      const { text, count } = await buildSettingsJsonText();
      if (!text) {
        toolsLogNotice(getUIText("settings_not_loaded", "Settings not loaded"), { label: "copy settings" });
        return;
      }
      copyToClipboard(text);
      toolsLogNotice(getUIText("copy_settings_done", "{count} params copied", { count }), { label: "copy settings" });
    } catch (e) {
      showError("copy settings", e);
    }
  });

  bindOnce("btnViewSettings", async () => {
    try {
      const { text, count } = await buildSettingsJsonText();
      if (!text) {
        toolsLogNotice(getUIText("settings_not_loaded", "Settings not loaded"), { label: "view settings" });
        return;
      }
      appAlert(text, {
        title: getUIText("settings_title", "Settings ({count} params)", { count }),
        copyText: text,
      });
    } catch (e) {
      showError("view settings", e);
    }
  });

  bindOnce("btnReboot", async () => {
    const button = document.getElementById("btnReboot");
    if (button.disabled) return;
    button.disabled = true;
    async function allowGeneralRestart() {
      const status = await refreshGitPullStatus({ ttlMs: 0, localOnly: true });
      const view = gitUpdateView(status);
      if (view.ready) {
        document.getElementById("btnUpdateReboot").scrollIntoView({ block: "nearest" });
      } else if (view.waiting || (view.hasError && !onlyPastAutoUpdateFailure(status))) {
        showAppToast(view.message, { tone: "error" });
      } else {
        return true;
      }
      return false;
    }
    try {
      if (!await allowGeneralRestart()) return;
      if (!await appConfirm(UI_STRINGS[LANG].confirm_reboot || "Reboot now?", {
        title: getUIText("hybrid_general_reboot", "Restart device"), confirmDanger: true,
      })) return;
      if (await allowGeneralRestart()) await runTool("reboot");
    } catch (error) {
      showError("reboot", error);
    } finally {
      button.disabled = false;
    }
  });

  const sysCmdForm = document.getElementById("sysCmdForm");
  const sysCmdInput = document.getElementById("sysCmdInput");
  bindNodeOnce(sysCmdForm, "submitBound", (ev) => {
    ev.preventDefault();
    runSystemCommand();
  }, "submit");

  const btnSysCmdInfo = document.getElementById("btnSysCmdInfo");
  const sysCmdHelpPanel = document.getElementById("sysCmdHelpPanel");
  const maybeShowSysCmdHint = () => {
    if (!sysCmdInput || !sysCmdHelpPanel || !sysCmdHelpPanel.hidden) return;
    const now = Date.now();
    const cooldownUntil = Number(sysCmdInput.dataset.hintCooldownUntil || "0");
    if (now < cooldownUntil) return;
    sysCmdInput.dataset.hintCooldownUntil = String(now + 3200);
    showAppToast(getUIText("sys_cmd_help", "Allowed: pull, status, branch, log, git ..., df, free, uptime"), {
      tone: "hint",
      duration: 1700,
    });
  };

  bindNodeOnce(sysCmdInput, "hintFocusBound", () => {
    if (!sysCmdInput.value.trim()) maybeShowSysCmdHint();
  }, "focus");

  bindNodeOnce(sysCmdInput, "hintInputBound", () => {
    if (sysCmdInput.value.trim().length === 1) maybeShowSysCmdHint();
  }, "input");

  bindNodeOnce(btnSysCmdInfo, "toggleBound", () => {
    if (!sysCmdHelpPanel) return;
    const nextOpen = sysCmdHelpPanel.hidden;
    sysCmdHelpPanel.hidden = !nextOpen;
    btnSysCmdInfo.setAttribute("aria-expanded", nextOpen ? "true" : "false");
  });
}

// Home can open details before the tools page has ever been initialized.
for (const [id, versionId, titleKey] of [["homeUpdateDetail", "nordicHomeVersion", "nordic_device_update"], ["deviceUpdateDetail", "deviceVersion", "v2_software"]]) {
  const detail = document.getElementById(id);
  detail?.addEventListener("click", () => {
    const status = gitPullStatus || {};
    const auto = status.auto_update || {};
    const staged = status.staged_update || {};
    const target = staged.target_commit || status.manualStagedCommit || auto.target_head;
    const text = [
      document.getElementById(versionId).textContent,
      target && [staged.from_commit || status.head, target].filter(Boolean).join(" → "),
      gitUpdateView(status, updateRestart).message,
      status.request_error, status.fetch_error, status.error, auto.error, auto.error_code,
      document.getElementById("toolsUpdateAgo")?.textContent,
    ].filter(Boolean).join("\n");
    appAlert(redactUpdateText(text), { title: getUIText(titleKey, "Update") });
  });
}

const CarrotToolsRuntime = Object.freeze({
  openRoadViewerSettings,
  get gitStatus() { return gitPullStatus; },
  get updateView() { return gitUpdateView(gitPullStatus || {}, updateRestart); },
  init: initToolsPage,
  refreshGitPullStatus,
  checkForGitUpdate,
  renderLanguage: rerenderPageLangUi,
  run: runTool,
  scheduleWarmup: scheduleUiWarmup,
  showError,
  logNotice: toolsLogNotice,
  getCommandPreview: getToolCommandPreview,
  renderMeta: renderToolsMeta,
});

Object.assign(globalThis, {
  CarrotLocalVoice: localVoice,
  CarrotToolsRuntime,
  initToolsPage,
  refreshGitPullStatus,
  rerenderPageLangUi,
  runTool,
  scheduleUiWarmup,
  showError,
  toolsLogNotice,
  getToolCommandPreview,
  renderToolsMeta,
});

export {
  CarrotToolsRuntime,
  initToolsPage,
  refreshGitPullStatus,
  rerenderPageLangUi,
  runTool,
  scheduleUiWarmup,
  showError,
  toolsLogNotice,
  getToolCommandPreview,
  renderToolsMeta,
};
