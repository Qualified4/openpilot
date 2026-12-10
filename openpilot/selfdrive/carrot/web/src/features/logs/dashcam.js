"use strict";

import { ensureRoadViewerConnection, roadViewerError, chooseRoadViewerVideos } from "../road_viewer/index.js";

import { dashcamReadStateStore } from "./dashcam_player_session.js";
import { createLogsSegmentStatusTag } from "./player/components.js";
import { loadScreenrecordVideos } from "./screenrecord.js";
import { openRouteSummary } from "./route_summary/index.js";
import {
  formatLogBytes,
  formatRelativeEpoch,
  getLogsScroller,
  hydrateLogsLazyImages,
  isLogsPageActive,
  localizeRelativeLabel,
  logsActiveTab,
  logsEmptyStateHtml,
  logsLoadingSkeletonHtml,
  logsScrollTops,
  openLogsVideoPlayer,
  restoreLogsScrollTop,
  syncLogsMenu,
  unobserveLogsLazyImages,
} from "./runtime.js";
import {
  createDashcamUploadProgressModel,
  dashcamUploadProgressState,
} from "./upload_progress.js";
import { dashcamUploadEta, dashcamUploadRecovery, dashcamUploadSpeed, dashcamUploadStats } from "./upload_summary.js";
import {
  fetchUploadSnapshotWithRetry,
  isUploadPollRetryableError,
  pollUploadJobSnapshots,
  waitUntilVisibleOrTimeout,
} from "./upload_poll.js";

// Logs page — Dashcam tab.
// Route + segment virtual listing, FFmpeg thumb/preview lazy load,
// segment selection, web upload (with cancel/resume), segment menu, player.

const DASHCAM_UPLOAD_JOB_STORAGE_KEY = "carrot_dashcam_upload_job_id";
const DASHCAM_SORT_STORAGE_KEY = "carrot_dashcam_segment_sort";
const DASHCAM_SEGMENT_NAME_LIMIT_MAX = 2000;
const DASHCAM_ROUTE_PAGE_MIN = 10;
const DASHCAM_ROUTE_PAGE_MAX = 40;
const DASHCAM_ROUTE_PAGE_VIEWPORTS = 3;
const DASHCAM_SEGMENT_PAGE_SIZE = 10;
const DASHCAM_ROUTE_BAR_LIMIT = 20;
const DASHCAM_SEGMENT_SECONDS = 60;
const DASHCAM_REPLAY_TIME_TOLERANCE_SECONDS = 120;
const DASHCAM_LOAD_AHEAD_VIEWPORTS = 1.5;
const DASHCAM_ROUTE_WINDOW_OVERSCAN_VIEWPORTS = 1.25;
const DASHCAM_UPLOAD_POLL_INTERVAL_MS = 160;
const DASHCAM_UPLOAD_POLL_TIMEOUT_MS = 10000;
const DASHCAM_UPLOAD_PROGRESS_MIN_VISIBLE_MS = 800;
const DASHCAM_UPLOAD_PROGRESS_FINISH_HOLD_MS = 240;
const DASHCAM_UPLOAD_RESULT_VISIBLE_LIMIT = 5;
let dashcamUploadActiveJobId = null;
let dashcamUploadResumePromise = null;
// Progress of the upload this page is polling; its dialog may be hidden.
let dashcamUploadProgress = null;
let dashcamUploadBanner = null;
let dashcamReadStateLoadPromise = null;
let dashcamReadStateWritePromise = Promise.resolve();
let dashcamReadStateInteracted = false;

const dashcamState = {
  hiddenLockedSegments: 0,
  isOnroad: false,
  driveStateUnavailable: false,
  currentRoute: null,
  storage: null,
  deletingRoutes: new Set(),
  initialized: false,
  loading: false,
  routes: [],
  expanded: new Set(),
  selected: new Set(),
  refreshTimer: null,
  loadingMore: false,
  loadingSegments: new Set(),
  segmentScrollTops: Object.create(null),
  scrollBusy: false,
  scrollTimer: null,
  renderFrame: 0,
  loadSeq: 0,
  replayLoadSeq: 0,
  layoutBound: false,
  layoutTimer: null,
  landscape: null,
  layoutKey: "",
  total: 0,
  nextOffset: 0,
  hasMore: false,
  routeHeight: 96,
  routeHeights: Object.create(null),
  windowStart: 0,
  windowEnd: 0,
  signature: "",
  sort: "asc",
};

function readDashcamSortPreference() {
  try {
    const stored = localStorage.getItem(DASHCAM_SORT_STORAGE_KEY);
    return stored === "desc" ? "desc" : "asc";
  } catch {
    return "asc";
  }
}
dashcamState.sort = readDashcamSortPreference();

function dashcamSortDirection() {
  return dashcamState.sort === "desc" ? "desc" : "asc";
}

function dashcamSegmentIndex(segment) {
  const parts = String(segment || "").split("--");
  const n = Number.parseInt(parts[parts.length - 1] || "0", 10);
  return Number.isFinite(n) ? n : 0;
}

function dashcamRouteTitle(route) {
  return String(route || "").replace(/^0+(?=\d{3})/, "");
}

function dashcamApiPath(kind, segment) {
  return `/api/dashcam/${kind}/${encodeURIComponent(segment)}`;
}

function setDashcamStatus(message, tone = "") {
  const status = document.getElementById("dashcamStatus");
  if (!status) return;
  status.textContent = message || "";
  status.hidden = !message;
  status.classList.toggle("is-error", tone === "error");
}

function setDashcamMeta(message) {
  const meta = document.getElementById("dashcamMeta");
  if (meta) meta.textContent = message;
}

function renderDashcamStorage() {
  const host = document.getElementById("dashcamStorage");
  if (!host) return;
  const storage = dashcamState.storage;
  const isOnroad = Boolean(dashcamState.isOnroad);
  const stateUnavailable = Boolean(dashcamState.driveStateUnavailable);
  const totalBytes = Number(storage?.totalBytes) || 0;
  const availableBytes = Math.max(0, Number(storage?.availableBytes) || 0);
  const usedBytes = Math.max(0, Number(storage?.usedBytes) || Math.max(0, totalBytes - availableBytes));
  if (totalBytes <= 0 && !isOnroad && !stateUnavailable) {
    host.hidden = true;
    host.replaceChildren();
    return;
  }
  const usedPct = totalBytes > 0 ? Math.min(100, Math.max(0, Math.round((usedBytes / totalBytes) * 100))) : 0;
  const toneClass = usedPct >= 90 ? " is-danger" : usedPct >= 80 ? " is-warn" : "";
  const summaryText = totalBytes > 0
    ? getUIText("dashcam_storage_used_summary", "Storage used {used} / {total}", {
      used: formatLogBytes(usedBytes),
      total: formatLogBytes(totalBytes),
    })
    : "";
  const badgeHtml = isOnroad
    ? `<span class="dashcam-storage__badge">${escapeHtml(getUIText("dashcam_onroad_protected", "Driving · Delete protected"))}</span>`
    : stateUnavailable
      ? `<span class="dashcam-storage__badge">${escapeHtml(getUIText("dashcam_delete_blocked_unavailable", "Cannot verify driving state; deletion is blocked."))}</span>`
      : "";
  const barHtml = totalBytes > 0
    ? `<div class="dashcam-storage__bar" role="progressbar" aria-valuemin="0" aria-valuemax="100" aria-valuenow="${usedPct}" aria-label="${escapeHtml(summaryText)}"><span class="dashcam-storage__fill${toneClass}" style="width:${usedPct}%"></span></div>`
    : "";
  host.innerHTML = `<div class="dashcam-storage__row">${summaryText ? `<span class="dashcam-storage__text">${escapeHtml(summaryText)}</span>` : ""}${badgeHtml}</div>${barHtml}`;
  host.hidden = false;
}

function dashcamRoutesSignature(routes) {
  return (routes || []).map((entry) => [
    entry.route || "",
    entry.segmentCount || 0,
    entry.sizeBytes || 0,
    entry.preserved ? "1" : "0",
    entry.isActive ? "1" : "0",
    entry.deletable === false ? "0" : "1",
    entry.deleteBlockReason || "",
    entry.routeStartEpoch || 0,
    entry.routeEndEpoch || 0,
    entry.segmentsNextOffset ?? "",
    entry.segmentsHasMore ? "1" : "0",
    roadViewerRenderKey(entry),
    ...(entry.segmentFolders || []),
  ].join("|")).join("\n")
    + "|" + (dashcamState.isOnroad ? "1" : "0")
    + "|" + (dashcamState.driveStateUnavailable ? "1" : "0")
    + "|" + (typeof LANG !== "undefined" ? LANG : "");
}

function dashcamDefaultRouteHeight() {
  return 96;
}

function isDashcamSplitMode() {
  return window.matchMedia?.("(min-width: 768px)")?.matches === true;
}

function dashcamLayoutKey() {
  const wide = window.matchMedia?.("(min-width: 900px)")?.matches ? "wide" : "narrow";
  const compact = isDashcamSplitMode() ? "landscape" : "portrait";
  return `${compact}:${wide}:${window.innerWidth}x${window.innerHeight}`;
}

function dashcamRouteHeightFor(route) {
  const key = String(route || "");
  const cached = Number(dashcamState.routeHeights?.[key]);
  if (Number.isFinite(cached) && cached > 0) return cached;
  const fallback = Number(dashcamState.routeHeight) || dashcamDefaultRouteHeight();
  return Math.max(56, fallback);
}

function dashcamRoutePageSize(scroller = document.getElementById("dashcamRoutes")) {
  const rowHeight = Math.max(56, dashcamRouteHeightFor(""));
  const viewportHeight = Math.max(rowHeight, scroller?.clientHeight || window.innerHeight || rowHeight);
  const visibleRows = Math.max(1, Math.ceil(viewportHeight / rowHeight));
  return Math.max(
    DASHCAM_ROUTE_PAGE_MIN,
    Math.min(DASHCAM_ROUTE_PAGE_MAX, visibleRows * DASHCAM_ROUTE_PAGE_VIEWPORTS)
  );
}

function dashcamRouteGap(host) {
  const styles = window.getComputedStyle?.(host);
  return Number.parseFloat(styles?.rowGap || styles?.gap || "0") || 0;
}

function dashcamWindowFor(host, routes) {
  const list = Array.isArray(routes) ? routes : [];
  const count = list.length;
  const viewportHeight = Math.max(1, host?.clientHeight || dashcamDefaultRouteHeight() * 2);
  const scrollTop = Math.max(0, host?.scrollTop || 0);
  const rowHeight = Math.max(56, dashcamRouteHeightFor(""));
  const overscanPx = Math.max(rowHeight * 2, viewportHeight * DASHCAM_ROUTE_WINDOW_OVERSCAN_VIEWPORTS);
  const minTop = Math.max(0, scrollTop - overscanPx);
  const maxBottom = scrollTop + viewportHeight + overscanPx;
  const gap = dashcamRouteGap(host);

  let start = 0;
  let end = 0;
  let topHeight = 0;
  let cursor = 0;

  while (start < count) {
    const height = dashcamRouteHeightFor(list[start]?.route) + (start > 0 ? gap : 0);
    if (cursor + height >= minTop) break;
    cursor += height;
    topHeight = cursor;
    start += 1;
  }

  end = start;
  let endHeight = topHeight;
  while (end < count && endHeight < maxBottom) {
    endHeight += dashcamRouteHeightFor(list[end]?.route) + (end > 0 ? gap : 0);
    end += 1;
  }
  const minEnd = Math.min(count, Math.max(end + Math.ceil(overscanPx / rowHeight), start + 1));
  while (end < minEnd) {
    endHeight += dashcamRouteHeightFor(list[end]?.route) + (end > 0 ? gap : 0);
    end += 1;
  }

  let totalHeight = topHeight;
  for (let i = start; i < count; i += 1) {
    totalHeight += dashcamRouteHeightFor(list[i]?.route) + (i > 0 ? gap : 0);
  }

  const bottomHeight = Math.max(0, totalHeight - endHeight);
  return { start, end, topHeight, bottomHeight };
}

function dashcamShouldLoadMore(scroller) {
  if (!scroller || !dashcamState.hasMore || dashcamState.loading || dashcamState.loadingMore) return false;
  const remaining = scroller.scrollHeight - scroller.scrollTop - scroller.clientHeight;
  return remaining <= Math.max(360, scroller.clientHeight * DASHCAM_LOAD_AHEAD_VIEWPORTS);
}

function cancelDashcamRouteRender() {
  if (dashcamState.renderFrame) {
    window.cancelAnimationFrame(dashcamState.renderFrame);
    dashcamState.renderFrame = 0;
  }
}

function setDashcamLoadingMoreUi(active) {
  const host = document.getElementById("dashcamRoutes");
  if (!host) return;
  host.classList.toggle("is-loading-more", Boolean(active));
}

function dashcamSpacerNode(height, position) {
  if (height <= 0) return null;
  const node = document.createElement("div");
  node.className = "dashcam-virtual-spacer";
  node.dataset.spacer = position;
  node.style.height = `${Math.round(height)}px`;
  return node;
}

function dashcamSegmentListRoute(list) {
  return list?.closest?.("[data-route-card]")?.dataset.routeCard || "";
}

function rememberDashcamSegmentScroll(list) {
  const route = dashcamSegmentListRoute(list);
  if (!route || !dashcamState.segmentScrollTops) return;
  dashcamState.segmentScrollTops[route] = Math.max(0, list.scrollTop || 0);
}

function rememberVisibleDashcamSegmentScrolls(host = document.getElementById("dashcamRoutes")) {
  if (!host) return;
  host.querySelectorAll(".dashcam-segment-list").forEach((list) => rememberDashcamSegmentScroll(list));
}

function restoreDashcamSegmentScroll(list) {
  const route = dashcamSegmentListRoute(list);
  if (!route || !dashcamState.segmentScrollTops) return;
  const nextTop = Number(dashcamState.segmentScrollTops[route]);
  if (!Number.isFinite(nextTop) || nextTop <= 0) return;
  list.scrollTop = nextTop;
}

function restoreVisibleDashcamSegmentScrolls(host = document.getElementById("dashcamRoutes")) {
  if (!host) return;
  host.querySelectorAll(".dashcam-segment-list").forEach((list) => restoreDashcamSegmentScroll(list));
  requestAnimationFrame(() => {
    if (!host.isConnected) return;
    host.querySelectorAll(".dashcam-segment-list").forEach((list) => restoreDashcamSegmentScroll(list));
  });
}

function roadViewerRenderKey(entry) {
  const status = entry?.road_viewer;
  if (!status?.paired) return "";
  return [
    status.status, status.uploaded_segments, status.total_segments,
    ...dashcamSegmentsForRoute(entry).map((segment) => status.segments?.[segment] || "unuploaded"),
  ].join(",");
}

function dashcamRouteRenderKey(entry) {
  const route = String(entry?.route || "");
  const selected = dashcamSelectedForRoute(entry || { segmentFolders: [] }).join(",");
  const segments = dashcamSegmentsForRoute(entry).join(",");
  return [
    isDashcamSplitMode() ? "landscape" : "portrait",
    dashcamState.expanded.has(route) ? "expanded" : "collapsed",
    typeof LANG !== "undefined" ? LANG : "",
    entry?.title || "",
    entry?.dateLabel || "",
    entry?.latestModifiedEpoch || "",
    entry?.latestModifiedLabel || "",
    entry?.routeStartEpoch || "",
    entry?.routeEndEpoch || "",
    entry?.sizeBytes || 0,
    entry?.preserved ? "preserved" : "",
    entry?.isActive ? "active" : "",
    entry?.deletable === false ? "locked" : "deletable",
    entry?.deleteBlockReason || "",
    dashcamState.isOnroad ? "onroad" : "offroad",
    dashcamState.driveStateUnavailable ? "unavailable" : "ready",
    dashcamState.deletingRoutes?.has(route) ? "deleting" : "",
    dashcamSegmentCountForRoute(entry),
    entry?.segmentsNextOffset ?? "",
    entry?.segmentsHasMore ? "more" : "done",
    dashcamState.loadingSegments?.has(route) ? "loading" : "idle",
    segments,
    roadViewerRenderKey(entry),
    selected,
  ].join("|");
}

function dashcamRouteNode(entry, index, existingCards, options = {}) {
  const route = String(entry?.route || "");
  const nextRenderKey = dashcamRouteRenderKey(entry);
  const existing = route ? existingCards.get(route) : null;
  if (existing && existing.dataset.renderKey === nextRenderKey) {
    existing.style.setProperty("--i", String(index));
    existing.dataset.routeIndex = String(index);
    existing.classList.remove("ui-stagger-item");
    existing.querySelectorAll(".ui-stagger-item").forEach((node) => node.classList.remove("ui-stagger-item"));
    return existing;
  }
  const template = document.createElement("template");
  template.innerHTML = dashcamRouteCardHtml(entry, index, {
    animate: options.animate,
    animateIndex: index,
  });
  return template.content.firstElementChild;
}

function patchDashcamWindow(host, routes, view, options = {}) {
  rememberVisibleDashcamSegmentScrolls(host);
  const existingCards = new Map(
    Array.from(host.querySelectorAll("[data-route-card]"))
      .map((node) => [node.dataset.routeCard || "", node])
      .filter(([route]) => Boolean(route))
  );
  const frag = document.createDocumentFragment();
  const topSpacer = dashcamSpacerNode(view.topHeight, "top");
  const bottomSpacer = dashcamSpacerNode(view.bottomHeight, "bottom");
  if (topSpacer) frag.appendChild(topSpacer);
  routes.slice(view.start, view.end).forEach((entry, offset) => {
    const card = dashcamRouteNode(entry, view.start + offset, existingCards, options);
    if (card) frag.appendChild(card);
  });
  if (bottomSpacer) frag.appendChild(bottomSpacer);
  unobserveLogsLazyImages(host);
  unobserveDashcamSegmentLoaders(host);
  host.replaceChildren(frag);
  restoreVisibleDashcamSegmentScrolls(host);
}

function unobserveDashcamSegmentLoaders(host) {
  if (!dashcamSegmentLoaderObserver || !host) return;
  host.querySelectorAll?.("[data-segment-loader]").forEach((loader) => {
    dashcamSegmentLoaderObserver.unobserve(loader);
    delete loader.dataset.observed;
  });
}

function measureDashcamRouteHeights(host) {
  if (!host) return false;
  const gap = dashcamRouteGap(host);
  const cards = Array.from(host.querySelectorAll("[data-route-card]"));
  let changed = false;
  let total = 0;
  let measured = 0;

  cards.forEach((card) => {
    const route = card.dataset.routeCard || "";
    const index = Number.parseInt(card.dataset.routeIndex || "0", 10) || 0;
    const height = Math.max(56, card.getBoundingClientRect().height + (index > 0 ? gap : 0));
    if (!route || !Number.isFinite(height)) return;
    if (!dashcamState.expanded.has(route)) {
      total += height;
      measured += 1;
    }
    if (Math.abs((Number(dashcamState.routeHeights[route]) || 0) - height) > 1) {
      dashcamState.routeHeights[route] = height;
      changed = true;
    }
  });

  if (measured) {
    const average = total / measured;
    if (Number.isFinite(average) && Math.abs(average - dashcamState.routeHeight) > 1) {
      dashcamState.routeHeight = average;
      changed = true;
    }
  }

  return changed;
}

function scheduleDashcamWindowRender() {
  if (dashcamState.renderFrame) return;
  dashcamState.renderFrame = requestAnimationFrame(() => {
    dashcamState.renderFrame = 0;
    renderDashcamRoutes({ preserve: true, animate: false });
  });
}

function dashcamWindowNeedsRender(host) {
  if (!host || !(dashcamState.routes || []).length) return false;
  const cards = Array.from(host.querySelectorAll("[data-route-card]"));
  if (!cards.length) return true;
  const hostRect = host.getBoundingClientRect();
  const firstRect = cards[0].getBoundingClientRect();
  const lastRect = cards[cards.length - 1].getBoundingClientRect();
  const buffer = dashcamRouteHeightFor("") * 2;
  return firstRect.top > hostRect.top - buffer || lastRect.bottom < hostRect.bottom + buffer;
}

function maybeLoadMoreDashcamRoutes(scroller = document.getElementById("dashcamRoutes")) {
  if (!dashcamShouldLoadMore(scroller)) return;
  loadDashcamRoutes({ silent: true, append: true }).catch(() => {});
}

function dashcamSegmentsForRoute(entry) {
  return Array.isArray(entry?.segmentFolders) ? entry.segmentFolders : [];
}

function dashcamSegmentCountForRoute(entry) {
  const total = Number(entry?.segmentCount);
  const loaded = dashcamSegmentsForRoute(entry).length;
  return Number.isFinite(total) && total >= loaded ? total : loaded;
}

function dashcamRouteHasMoreSegments(entry) {
  return Boolean(entry?.segmentsHasMore) || dashcamSegmentsForRoute(entry).length < dashcamSegmentCountForRoute(entry);
}

function dashcamSegmentNextOffset(entry) {
  const next = Number(entry?.segmentsNextOffset);
  if (Number.isFinite(next) && next >= 0) return next;
  return dashcamSegmentsForRoute(entry).length;
}

function mergeDashcamSegments(existing, incoming, sort = dashcamSortDirection()) {
  const merged = [];
  const seen = new Set();
  [...(existing || []), ...(incoming || [])].forEach((segment) => {
    if (!segment || seen.has(segment)) return;
    seen.add(segment);
    merged.push(segment);
  });
  const sign = sort === "desc" ? -1 : 1;
  return merged.sort((a, b) => sign * (dashcamSegmentIndex(a) - dashcamSegmentIndex(b)));
}

function mergeDashcamRoutePage(entry, existing) {
  if (!entry || !existing) return entry;
  const route = String(entry.route || "");
  if (!route || route !== existing.route) return entry;
  const incomingSegments = dashcamSegmentsForRoute(entry);
  const existingSegments = dashcamSegmentsForRoute(existing);
  if (existingSegments.length <= incomingSegments.length) return entry;

  const mergedSegments = mergeDashcamSegments(incomingSegments, existingSegments);
  const total = Math.max(dashcamSegmentCountForRoute(entry), mergedSegments.length);
  return {
    ...entry,
    segmentFolders: mergedSegments,
    segmentTimes: { ...(existing.segmentTimes || {}), ...(entry.segmentTimes || {}) },
    segmentCount: total,
    segmentsNextOffset: mergedSegments.length < total
      ? Math.max(dashcamSegmentNextOffset(entry), dashcamSegmentNextOffset(existing), mergedSegments.length)
      : null,
    segmentsHasMore: mergedSegments.length < total,
  };
}

function dashcamDateParts(epochSeconds) {
  const epoch = Number(epochSeconds || 0);
  if (!Number.isFinite(epoch) || epoch <= 0) return null;
  const date = new Date(epoch * 1000);
  if (!Number.isFinite(date.getTime())) return null;
  const pad = (value) => String(value).padStart(2, "0");
  return {
    date: `${date.getFullYear()}.${pad(date.getMonth() + 1)}.${pad(date.getDate())}`,
    time: `${pad(date.getHours())}:${pad(date.getMinutes())}:${pad(date.getSeconds())}`,
  };
}

function formatDashcamTimeRange(startEpoch, endEpoch, options = {}) {
  const start = dashcamDateParts(startEpoch);
  const end = dashcamDateParts(endEpoch);
  if (!start || !end) return "";
  if (start.date === end.date) {
    return options.multiline
      ? `${start.date}\n${start.time} – ${end.time}`
      : `${start.date} ${start.time} – ${end.time}`;
  }
  return options.multiline
    ? `${start.date} ${start.time}\n– ${end.date} ${end.time}`
    : `${start.date} ${start.time} – ${end.date} ${end.time}`;
}

function dashcamPlayerGroup(entry, route) {
  const start = dashcamDateParts(entry?.routeStartEpoch);
  const end = dashcamDateParts(entry?.routeEndEpoch);
  const sameDate = start && end && start.date === end.date;
  return {
    route,
    title: entry?.title || dashcamRouteTitle(route),
    dateLabel: sameDate ? start.date : "",
    timeRange: start && end
      ? (sameDate ? `${start.time} – ${end.time}` : `${start.date} ${start.time} – ${end.date} ${end.time}`)
      : String(entry?.dateLabel || ""),
    segmentCount: dashcamSegmentCountForRoute(entry),
  };
}

function dashcamPlayerSegmentTimeLabel(entry, segment) {
  const time = dashcamSegmentTime(entry, segment);
  const start = dashcamDateParts(time?.startEpoch);
  const end = dashcamDateParts(time?.endEpoch);
  if (start && end) {
    return start.date === end.date
      ? `${start.time}–${end.time}`
      : `${start.date} ${start.time}–${end.date} ${end.time}`;
  }
  return formatDashcamSegmentTimeLabel(entry, segment);
}

function dashcamPlayerSegment(entry, route, segment) {
  const segmentIndex = dashcamSegmentIndex(segment);
  const time = dashcamSegmentTime(entry, segment);
  return Object.freeze({
    id: segment,
    name: `${getUIText("segment_label", "Segment")} ${segmentIndex}`,
    timeLabel: dashcamPlayerSegmentTimeLabel(entry, segment),
    title: `${dashcamRouteTitle(route)} · ${getUIText("segment_label", "Segment")} ${segmentIndex}`,
    subtitle: formatDashcamTimeRange(time?.startEpoch, time?.endEpoch),
    src: dashcamApiPath("video", segment),
    thumbnailSrc: dashcamApiPath("thumbnail", segment),
  });
}

function dashcamPlayerSegments(entry, route, segments) {
  return (segments || []).map((segment) => dashcamPlayerSegment(entry, route, segment));
}

function dashcamSegmentTime(entry, segment) {
  const value = entry?.segmentTimes?.[segment];
  return value && typeof value === "object" ? value : null;
}

function formatDashcamClock(epochSeconds) {
  const parts = dashcamDateParts(epochSeconds);
  return parts ? parts.time.slice(0, 5) : "";
}

function formatDashcamSegmentTimeLabel(entry, segment) {
  const time = dashcamSegmentTime(entry, segment);
  return formatDashcamClock(time?.startEpoch) || getUIText("segment_label", "Segment");
}

function formatDashcamSegmentFullTime(entry, segment) {
  const time = dashcamSegmentTime(entry, segment);
  return time ? formatDashcamTimeRange(time.startEpoch, time.endEpoch) : "";
}

function compactDashcamSegmentName(segment) {
  const value = String(segment || "").trim();
  if (value.length <= 22) return value;
  const parts = value.split("--");
  if (parts.length >= 3) {
    const device = parts[0].slice(0, 8);
    const route = parts[parts.length - 2].slice(-10);
    const index = parts[parts.length - 1];
    return `${device}…${route}--${index}`;
  }
  return `${value.slice(0, 10)}…${value.slice(-9)}`;
}

function normalizedDashcamReplayTime(entry, segment) {
  const raw = dashcamSegmentTime(entry, segment);
  const rawStart = Number(raw?.startEpoch || 0);
  const rawEnd = Number(raw?.endEpoch || 0);
  const candidates = Object.entries(entry?.segmentTimes || {})
    .map(([name, time]) => ({
      index: dashcamSegmentIndex(name),
      startEpoch: Number(time?.startEpoch || 0),
      endEpoch: Number(time?.endEpoch || 0),
    }))
    .filter((time) => time.startEpoch > 0 && time.endEpoch >= time.startEpoch)
    .sort((left, right) => left.index - right.index);
  const anchor = candidates[0];
  if (!anchor) return null;
  const targetIndex = dashcamSegmentIndex(segment);
  const expectedStart = anchor.startEpoch + (targetIndex - anchor.index) * DASHCAM_SEGMENT_SECONDS;
  const rawDuration = rawEnd - rawStart;
  const duration = rawDuration > 0 && rawDuration <= DASHCAM_REPLAY_TIME_TOLERANCE_SECONDS
    ? rawDuration
    : DASHCAM_SEGMENT_SECONDS;
  const useRawStart = rawStart > 0
    && Math.abs(rawStart - expectedStart) <= DASHCAM_REPLAY_TIME_TOLERANCE_SECONDS;
  const startEpoch = useRawStart ? rawStart : expectedStart;
  return { startEpoch, endEpoch: startEpoch + duration };
}

function formatDashcamReplayTitle(entry, segment) {
  const segmentName = compactDashcamSegmentName(segment);
  const time = normalizedDashcamReplayTime(entry, segment);
  const start = dashcamDateParts(time?.startEpoch);
  const end = dashcamDateParts(time?.endEpoch);
  if (start && end) {
    const timeLabel = `${start.time}–${end.time}`;
    return segmentName ? `${segmentName} · ${timeLabel}` : timeLabel;
  }
  return segmentName || `#${dashcamSegmentIndex(segment)}`;
}

let dashcamSegmentLoaderObserver = null;
function ensureDashcamSegmentLoaderObserver(scroller) {
  if (!scroller || !("IntersectionObserver" in window)) return null;
  if (dashcamSegmentLoaderObserver && dashcamSegmentLoaderObserver._root === scroller) {
    return dashcamSegmentLoaderObserver;
  }
  if (dashcamSegmentLoaderObserver) dashcamSegmentLoaderObserver.disconnect();
  dashcamSegmentLoaderObserver = new IntersectionObserver((entries) => {
    if (!isLogsPageActive()) return;
    entries.forEach((entry) => {
      if (!entry.isIntersecting) return;
      const route = entry.target.dataset?.route || "";
      if (!route || dashcamState.loadingSegments?.has(route)) return;
      loadDashcamSegments(route).catch(() => {});
    });
  }, { root: scroller, rootMargin: "240px 0px", threshold: 0.01 });
  dashcamSegmentLoaderObserver._root = scroller;
  return dashcamSegmentLoaderObserver;
}

function maybeLoadVisibleDashcamSegments(scroller = document.getElementById("dashcamRoutes")) {
  const panel = document.getElementById("dashcamDetail");
  if (panel && dashcamState.selectedRoute) scroller = panel;
  if (!scroller || !isLogsPageActive()) return;
  const observer = ensureDashcamSegmentLoaderObserver(scroller);
  if (observer) {
    scroller.querySelectorAll("[data-segment-loader]").forEach((loader) => {
      if (loader.dataset.observed === "1") return;
      loader.dataset.observed = "1";
      observer.observe(loader);
    });
    return;
  }
  // Fallback for environments without IntersectionObserver
  const hostRect = scroller.getBoundingClientRect();
  scroller.querySelectorAll("[data-segment-loader]").forEach((loader) => {
    const route = loader.dataset.route || "";
    if (!route || dashcamState.loadingSegments?.has(route)) return;
    const rect = loader.getBoundingClientRect();
    if (rect.top <= hostRect.bottom + 160 && rect.bottom >= hostRect.top - 40) {
      loadDashcamSegments(route).catch(() => {});
    }
  });
}

let segmentListPersistFrame = 0;
const segmentListPersistQueue = new Set();
function scheduleSegmentListScrollPersist(list) {
  if (!list) return;
  segmentListPersistQueue.add(list);
  if (segmentListPersistFrame) return;
  segmentListPersistFrame = requestAnimationFrame(() => {
    segmentListPersistFrame = 0;
    segmentListPersistQueue.forEach((node) => {
      if (node.isConnected) rememberDashcamSegmentScroll(node);
    });
    segmentListPersistQueue.clear();
  });
}

function dashcamSelectedForRoute(entry) {
  return dashcamSegmentsForRoute(entry).filter((segment) => dashcamState.selected.has(segment));
}

function dashcamSegmentReadStatusTag(segment) {
  return createLogsSegmentStatusTag(
    dashcamReadStateStore.statusFor(segment),
    {
      reading: getUIText("segment_reading", "Reading"),
      recent: getUIText("segment_recently_read", "Recently viewed"),
    },
  );
}

function dashcamSegmentReadStatusHtml(segment) {
  return dashcamSegmentReadStatusTag(segment)?.outerHTML || "";
}

function syncDashcamSegmentReadStatusUi() {
  const host = document.getElementById("logsDashcamPanel");
  if (!host) return;
  host.querySelectorAll(".dashcam-segment-tile[data-segment]").forEach((tile) => {
    const statusHost = tile.querySelector(".dashcam-segment-read-status");
    if (!statusHost) return;
    const tag = dashcamSegmentReadStatusTag(tile.dataset.segment);
    statusHost.replaceChildren(...(tag ? [tag] : []));
    statusHost.hidden = !tag;
  });
}

function persistDashcamRecentSegment(segment) {
  const recentSegment = String(segment || "").trim();
  if (!recentSegment) return Promise.resolve(null);
  const write = dashcamReadStateWritePromise
    .catch(() => null)
    .then(() => postJson("/api/dashcam/read-state", { recentSegment }));
  dashcamReadStateWritePromise = write;
  return write;
}

function selectDashcamReadSegment(segment) {
  dashcamReadStateInteracted = true;
  const before = dashcamReadStateStore.snapshot();
  const result = dashcamReadStateStore.select(segment);
  const recentSegment = result.state.previousSegment;
  if (
    result.changed
    && recentSegment
    && recentSegment !== before.previousSegment
  ) {
    persistDashcamRecentSegment(recentSegment).catch(() => {});
  }
  return result;
}

function finishDashcamReadSegment() {
  const result = dashcamReadStateStore.finish();
  if (result.changed && result.state.previousSegment) {
    persistDashcamRecentSegment(result.state.previousSegment).catch(() => {});
  }
  return result;
}

function loadDashcamReadState() {
  if (dashcamReadStateLoadPromise) return dashcamReadStateLoadPromise;
  dashcamReadStateLoadPromise = getJson("/api/dashcam/read-state")
    .then((response) => {
      if (!dashcamReadStateInteracted) {
        dashcamReadStateStore.restoreRecent(response?.recentSegment);
      }
      return dashcamReadStateStore.snapshot();
    })
    .catch(() => dashcamReadStateStore.snapshot());
  return dashcamReadStateLoadPromise;
}

function roadViewerRouteProgress(entry) {
  const upload = entry?.road_viewer;
  if (!upload?.paired || !Number(upload.total_segments)) return "";
  const total = Number(upload.total_segments);
  const sent = Math.min(total, Math.max(0, Number(upload.uploaded_segments) || 0));
  const label = getUIText("rv_route_status", "{status} · {uploaded}/{total}", {
    status: getUIText("rv_uploaded", "Sent"), uploaded: sent, total,
  });
  const states = upload.segments || {};
  const segmentState = (index) => states[`${entry.route}--${index}`] || (sent === total ? "uploaded" : "unuploaded");
  const visible = Math.min(total, DASHCAM_ROUTE_BAR_LIMIT);
  const bars = Array.from({length: visible}, (_, i) => {
    const state = segmentState(i);
    return `<i class="${state === "uploaded" ? "sent" : state === "partial" ? "partial" : ""}"></i>`;
  });
  if (total > visible) {
    let moreState = "uploaded";
    for (let i = visible; i < total; i++) {
      const state = segmentState(i);
      if (state === "partial") {
        moreState = state;
        break;
      }
      if (state !== "uploaded") moreState = "unuploaded";
    }
    bars.push(`<span class="nordic-segment-more" data-status="${moreState}" title="+${total - visible}">+</span>`);
  }
  return `<div class="nordic-progress-chips" role="img" aria-label="${escapeHtml(label)}"><div class="nordic-segment-bar" aria-hidden="true">${bars.join("")}</div></div>`;
}

function roadViewerPendingSegments(status) {
  if (typeof status?.total_segments !== "number" || typeof status.uploaded_segments !== "number") return null;
  return Math.max(0, status.total_segments - status.uploaded_segments);
}

async function loadRoadViewerRouteSummary(collect = false, { signal, onlyUnuploaded = true } = {}) {
  let offset = 0;
  let count = 0;
  let total = 0;
  let firstRoute = null;
  let latestRoute = null;
  let paired = null;
  const names = [];
  do {
    const result = await requestJson(`/api/dashcam/routes?offset=${offset}&limit=200&segment_limit=1`, { signal, cache: "no-store" });
    const transferRoutes = [];
    for (const entry of result.routes || []) {
      const rv = entry.road_viewer || {};
      total += dashcamSegmentCountForRoute(entry);
      if (typeof rv.paired === "boolean") paired = paired === false ? false : rv.paired;
      if (rv.paired === false && !collect) continue;
      const pending = roadViewerPendingSegments(rv);
      if (collect && (!onlyUnuploaded || pending !== 0)) transferRoutes.push(entry.route);
      count += pending ?? 0;
      if (pending && !firstRoute) {
        firstRoute = entry.route;
        latestRoute = { route: entry.route, startEpoch: entry.routeStartEpoch, endEpoch: entry.routeEndEpoch, pendingCount: pending };
      }
    }
    // Limit simultaneous reads from device storage for long recording histories.
    for (let i = 0; i < transferRoutes.length; i += 4) {
      const batches = await Promise.all(transferRoutes.slice(i, i + 4).map(route => fetchAllDashcamSegmentNames(route, onlyUnuploaded)));
      for (const batch of batches) names.push(...batch);
    }
    const next = Number(result.nextOffset);
    if (!result.hasMore || !Number.isFinite(next) || next <= offset) {
      return { count, total, firstRoute, latestRoute, names, paired, incomplete: Boolean(result.hasMore) };
    }
    offset = next;
  } while (offset > 0);
}

function roadViewerStatusBadge(entry, segment = null) {
  const upload = entry?.road_viewer;
  if (!upload?.paired) return "";
  const state = segment ? upload.segments?.[segment] : upload.status;
  const label = state === "uploaded" ? getUIText("rv_uploaded", "Sent")
    : state === "partial" ? getUIText("rv_partial", "Partly sent")
      : getUIText("rv_unuploaded", "Unsent");
  const text = segment || state === "uploaded" ? label : getUIText("rv_route_status", "{status} · {uploaded}/{total}", {
    status: label, uploaded: upload.uploaded_segments, total: upload.total_segments,
  });
  return `<span class="dashcam-rv-status" title="${escapeHtml(getUIText("rv_send", "Send to Road Viewer"))}">${escapeHtml(text)}</span>`;
}

function dashcamSegmentTileHtml(route, segment, segmentIndex, options = {}) {
  const entry = options.entry || (dashcamState.routes || []).find((item) => item.route === route);
  const compactSegments = options.compact === true;
  const animate = options.animate === true;
  const routeAttr = escapeHtml(route);
  const segAttr = escapeHtml(segment);
  const timeLabel = escapeHtml(formatDashcamSegmentTimeLabel(entry, segment));
  const readStatus = dashcamSegmentReadStatusHtml(segment);
  const checked = dashcamState.selected.has(segment) ? " checked" : "";
  const tileClass = [
    "dashcam-segment-tile",
    compactSegments ? "dashcam-segment-tile--compact" : "",
    animate ? "dashcam-segment-tile--append" : "",
  ].filter(Boolean).join(" ");
  const thumbClass = compactSegments ? "dashcam-segment-thumb dashcam-segment-thumb--compact" : "dashcam-segment-thumb";
  const checkClass = compactSegments ? "dashcam-segment-check dashcam-segment-check--compact" : "dashcam-segment-check";
  return `<div class="${tileClass}" style="--i:${segmentIndex}" data-action="play" data-route="${routeAttr}" data-segment="${segAttr}">
    <div class="${thumbClass}">
      <img class="logs-lazy-img" loading="lazy" decoding="async" fetchpriority="low" data-src="${dashcamApiPath("thumbnail", segment)}" alt="">
      <label class="${checkClass}" title="${escapeHtml(getUIText("select_all", "Select"))}" onclick="event.stopPropagation()">
        <input type="checkbox" data-action="select-segment" data-segment="${segAttr}"${checked}>
      </label>
    </div>
    <div class="dashcam-segment-body">
      <div class="dashcam-segment-topline">
        <div class="dashcam-segment-badge">${timeLabel}</div>
        ${roadViewerStatusBadge(entry, segment)}
        <span class="dashcam-segment-read-status"${readStatus ? "" : " hidden"}>${readStatus}</span>
      </div>
      <div class="dashcam-segment-name" title="${segAttr}">${escapeHtml(getUIText("segment_label", "Segment"))} ${dashcamSegmentIndex(segment)}</div>
    </div>
    <button class="dashcam-menu-btn" type="button" data-action="segment-menu" data-route="${routeAttr}" data-segment="${segAttr}" aria-label="${escapeHtml(getUIText("segment_menu", "Segment menu"))}" title="${escapeHtml(getUIText("segment_menu", "Segment menu"))}">
      <svg viewBox="0 0 24 24"><path fill="currentColor" d="M12 8a2 2 0 1 0 0-4 2 2 0 0 0 0 4m0 2a2 2 0 1 0 0 4 2 2 0 0 0 0-4m0 6a2 2 0 1 0 0 4 2 2 0 0 0 0-4"/></svg>
    </button>
  </div>`;
}

function dashcamRouteCardHtml(entry, index = 0, options = {}) {
  const animate = options.animate !== false;
  const animateIndex = Number.isFinite(options.animateIndex) ? options.animateIndex : index;
  const route = String(entry.route || "");
  const renderKey = escapeHtml(dashcamRouteRenderKey(entry));
  const segments = dashcamSegmentsForRoute(entry);
  const segmentCount = dashcamSegmentCountForRoute(entry);
  const loadedCount = segments.length;
  const hasMoreSegments = dashcamRouteHasMoreSegments(entry);
  const loadingSegments = dashcamState.loadingSegments?.has(route);
  const expanded = options.detail === true;
  const selectedRoute = dashcamState.selectedRoute === route;
  const compactSegments = !isDashcamSplitMode();
  const shouldRenderSegments = expanded;
  const selected = dashcamSelectedForRoute(entry);
  const allSelected = segmentCount > 0 && selected.length === segmentCount;
  const selectLabel = allSelected
    ? getUIText("deselect_all", "Deselect all")
    : getUIText("select_all", "Select all");
  const representative = segments[0] || "";
  const routeAttr = escapeHtml(route);
  const sequence = /^(\d+)--[a-z0-9]+$/i.exec(route);
  const title = escapeHtml(sequence ? getUIText("drive_number", "Drive {number}", { number: Number(sequence[1]) }) : entry.title || dashcamRouteTitle(route));
  const routeTimeRange = formatDashcamTimeRange(entry.routeStartEpoch, entry.routeEndEpoch, { multiline: true });
  const routeDate = escapeHtml(routeTimeRange.replace("\n", " · ") || entry.dateLabel || "—");
  const counts = escapeHtml(getUIText("segment_count", "{count} segments", { count: segmentCount }));
  const sizeBytes = Number(entry.sizeBytes) || 0;
  const subtitleText = sizeBytes > 0 ? `${counts} · ${escapeHtml(formatLogBytes(sizeBytes))}` : counts;
  const isDeleting = dashcamState.deletingRoutes?.has(route) === true;
  const isOnroad = Boolean(dashcamState.isOnroad || entry.deleteBlockReason === "onroad");
  const isUnavailable = Boolean(dashcamState.driveStateUnavailable || entry.deleteBlockReason === "state_unavailable");
  const isActive = Boolean(entry.isActive || entry.deleteBlockReason === "active_route");
  const deletable = entry.deletable !== false && !isOnroad && !isUnavailable && !isActive;
  const deleteDisabled = !deletable || isDeleting;
  const protectedBadge = isActive
    ? `<span class="dashcam-route-badge dashcam-route-badge--protected">${escapeHtml(getUIText("dashcam_active_protected", "Recording"))}</span>`
    : isOnroad
      ? `<span class="dashcam-route-badge dashcam-route-badge--protected">${escapeHtml(getUIText("dashcam_onroad_protected", "Driving · Delete protected"))}</span>`
      : "";
  const preservedBadge = entry.preserved
    ? `<span class="dashcam-route-badge dashcam-route-badge--preserved">${escapeHtml(getUIText("dashcam_preserved_badge", "Preserved"))}</span>`
    : "";
  const deleteTitle = isActive
    ? getUIText("dashcam_delete_blocked_active", "Cannot delete a currently recording drive.")
    : isOnroad
      ? getUIText("dashcam_delete_blocked_onroad", "Cannot delete drive logs while driving.")
      : isUnavailable
        ? getUIText("dashcam_delete_blocked_unavailable", "Cannot verify driving state; deletion is blocked.")
        : getUIText("dashcam_delete_route", "Delete drive");
  const deleteLabel = isDeleting ? getUIText("dashcam_deleting", "Deleting...") : getUIText("delete", "Delete");
  const segmentList = shouldRenderSegments ? segments.map((segment, segmentIndex) => {
    return dashcamSegmentTileHtml(route, segment, segmentIndex, { compact: compactSegments, entry });
  }).join("") : "";
  const segmentLoader = shouldRenderSegments && hasMoreSegments
    ? `<div class="dashcam-segment-loader${loadingSegments ? " is-loading" : ""}" data-segment-loader="1" data-route="${routeAttr}" aria-hidden="true"></div>`
    : "";

  const pending = roadViewerPendingSegments(entry.road_viewer);
  const unsentLabel = getUIText("rv_send_unsent", "Send unsent segments only");
  const sendLabel = getUIText("rv_send_all", "Send all");
  return `<article class="dashcam-route-card${animate ? " ui-stagger-item" : ""}"${animate ? ` style="--i:${animateIndex}"` : ""} data-route-card="${routeAttr}" data-route-index="${index}" data-render-key="${renderKey}">
    <div class="dashcam-route-main">
      <div class="dashcam-route-head" ${expanded ? "" : `data-action="toggle-route" data-route="${routeAttr}"`}>
        <div class="dashcam-route-titleblock">
          <div class="dashcam-route-title">${routeDate === "—" ? title : routeDate}</div>
          <div class="dashcam-route-subtitle">${subtitleText}</div>
          ${protectedBadge}
          ${preservedBadge}
          ${roadViewerStatusBadge(entry)}
          ${roadViewerRouteProgress(entry)}
        </div>
        <button class="dashcam-expand-btn" type="button" data-action="${expanded ? "close-route" : "toggle-route"}" data-route="${routeAttr}" aria-expanded="${selectedRoute}" aria-label="${escapeHtml(expanded ? getUIText("back", "Back") : getUIText("show_segments", "Show segments"))}">
          <svg viewBox="0 0 24 24"><path fill="currentColor" d="${expanded ? "M7.41 15.41 12 10.83l4.59 4.58L18 14l-6-6-6 6z" : "M7.41 8.59 12 13.17l4.59-4.58L18 10l-6 6-6-6z"}"/></svg>
        </button>
      </div>
      <div class="nordic-route-actions">
        <button type="button" class="btn" data-action="upload-route-all" data-route="${routeAttr}">${escapeHtml(sendLabel)}</button>
        <button type="button" class="btn hybrid-primary" data-action="upload-route-unuploaded" data-route="${routeAttr}"${pending === 0 ? " disabled" : ""}>${escapeHtml(unsentLabel)}${pending == null ? "" : ` · ${pending}`}</button>
      </div>
      ${expanded ? `<div class="dashcam-segments">
        <div class="dashcam-selection-row">
        ${representative ? `<button type="button" class="btn hybrid-route-play" data-action="play" data-route="${routeAttr}" data-segment="${escapeHtml(representative)}">${escapeHtml(getUIText("play", "Play"))}</button>` : ""}
        <span class="dashcam-selection-count">${escapeHtml(getUIText("selected_count", "{count} selected", { count: selected.length }))}</span>
        <button class="smallBtn" type="button" data-action="select-route" data-route="${routeAttr}" data-selected="${allSelected ? "1" : "0"}">${escapeHtml(selectLabel)}</button>
        <button class="smallBtn dashcam-group-menu-btn dashcam-group-menu-btn--row" type="button" data-action="route-menu" data-route="${routeAttr}">${escapeHtml(getUIText("group_menu", "Group menu"))}</button>
        <button class="smallBtn" type="button" data-action="upload-road-viewer" data-route="${routeAttr}"${selected.length ? "" : " hidden"}>${escapeHtml(getUIText("rv_send_selection", "Send selection"))}</button>
        </div>
        <div class="dashcam-segment-list">${segmentList}${segmentLoader}</div>
      </div>
      <div class="hybrid-local-manage">
        <h4>${escapeHtml(getUIText("hybrid_local", "Manage local drive"))}</h4>
        <button type="button" class="btn nordic-route-delete" data-action="delete-route" data-route="${routeAttr}"${deleteDisabled ? ' disabled aria-disabled="true"' : ""} aria-label="${escapeHtml(deleteTitle)}" title="${escapeHtml(deleteTitle)}">
          <svg viewBox="0 0 24 24" aria-hidden="true"><path fill="currentColor" d="M6 19c0 1.1.9 2 2 2h8c1.1 0 2-.9 2-2V7H6v12zM19 4h-3.5l-1-1h-5l-1 1H5v2h14V4z"/></svg>
          <span>${escapeHtml(deleteLabel)}</span>
        </button>
      </div>` : ""}
    </div>
  </article>`;
}

function renderDashcamDetail() {
  const host = document.getElementById("dashcamDetail");
  const card = document.getElementById("dashcamDetailCard");
  const records = document.getElementById("hybridRecords");
  if (!host || !card || !records) return;
  const route = dashcamState.selectedRoute;
  const entry = dashcamState.routes.find(item => item.route === route);
  records.classList.toggle("has-detail", Boolean(entry));
  const listState = dashcamState.loading && !dashcamState.routes.length ? "loading"
    : dashcamState.loadError && !dashcamState.routes.length ? "error"
    : dashcamState.routes.length ? "list" : "empty";
  records.dataset.listState = listState;
  const key = entry ? `${route}:${dashcamRouteRenderKey(entry)}` : listState;
  const detailHint = {
    loading: getUIText("loading", "Loading…"),
    error: getUIText("hybrid_retry_connection", "Check again"),
    empty: getUIText("no_completed_logs", "No completed logs available."),
    list: getUIText("hybrid_select_drive", "Select a drive to see its segments."),
  }[listState];
  if (key === card.dataset.detailKey) return;
  rememberVisibleDashcamSegmentScrolls(host);
  card.dataset.detailKey = key;
  card.innerHTML = entry
    ? dashcamRouteCardHtml(entry, 0, { animate: false, detail: true })
    : `<p role="status" class="hybrid-detail-hint">${escapeHtml(detailHint)}</p>`;
  restoreVisibleDashcamSegmentScrolls(host);
  hydrateLogsLazyImages(host);
  if (entry) requestAnimationFrame(() => maybeLoadVisibleDashcamSegments(host));
}

function openDashcamDetail(route, { push = true, entry } = {}) {
  const host = document.getElementById("dashcamRoutes");
  if (!host) return;
  const previous = dashcamState.selectedRoute;
  if (!previous && route) dashcamState.detailReturnScrollTop = host.scrollTop;
  if (entry && !dashcamState.routes.some(item => item.route === route)) {
    dashcamState.routes.push(entry);
    dashcamState.searchRoute = entry;
    dashcamState.signature = dashcamRoutesSignature(dashcamState.routes);
  }
  if (route && !dashcamState.routes.some(item => item.route === route)) return;
  dashcamState.selectedRoute = route || null;
  dashcamState.expanded = new Set(route ? [route] : []);
  if (push) {
    const state = { page: "logs", route: route || null, logsListBack: !history.state?.globalSearch && (history.state?.logsListBack || !previous) };
    if (previous || history.state?.globalSearch) history.replaceState(state, "");
    else history.pushState(state, "");
  }
  host.dataset.signature = "";
  renderDashcamRoutes({ animate: false });
  if (route) {
    loadDashcamSegments(route).catch(() => {});
  } else if (previous) {
    host.scrollTop = dashcamState.detailReturnScrollTop ?? 0;
    renderDashcamRoutes({ animate: false });
  }
}

function renderDashcamRoutes(options = {}) {
  const host = document.getElementById("dashcamRoutes");
  if (!host) return;
  const animate = options.animate !== false;
  const preserve = options.preserve === true;
  const routes = dashcamState.routes || [];
  cancelDashcamRouteRender();
  if (!isLogsPageActive()) return;
  renderDashcamDetail();
  if (dashcamState.loading && !routes.length) {
    setDashcamStatus(getUIText("loading", "Loading..."));
    host.innerHTML = logsLoadingSkeletonHtml("dashcam");
    host.dataset.signature = "";
    host.dataset.renderCount = "0";
    return;
  }
  if (dashcamState.loadError && !routes.length) {
    setDashcamStatus(dashcamState.loadError, "error");
    host.innerHTML = `<button class="btn" type="button" data-action="retry-routes">${escapeHtml(getUIText("hybrid_retry_connection", "Check again"))}</button>`;
    host.dataset.signature = "";
    host.dataset.renderCount = "0";
    return;
  }
  if (!routes.length) {
    host.innerHTML = logsEmptyStateHtml("dashcam", dashcamState.hiddenLockedSegments);
    host.dataset.signature = "";
    host.dataset.renderCount = "0";
    setDashcamStatus("");
    return;
  }
  setDashcamStatus("");
  const view = dashcamWindowFor(host, routes);
  const nextSignature = `${dashcamState.signature || dashcamRoutesSignature(routes)}|${dashcamState.selectedRoute || ""}|${dashcamLayoutKey()}|${view.start}:${view.end}|${Math.round(view.topHeight)}:${Math.round(view.bottomHeight)}`;
  if (preserve && host.dataset.signature === nextSignature) {
    hydrateLogsLazyImages(host);
    return;
  }
  patchDashcamWindow(host, routes, view, {
    animate,
  });
  host.dataset.signature = nextSignature;
  host.dataset.renderCount = String(view.end - view.start);
  host.dataset.windowStart = String(view.start);
  host.dataset.windowEnd = String(view.end);
  dashcamState.windowStart = view.start;
  dashcamState.windowEnd = view.end;
  hydrateLogsLazyImages(host);
  requestAnimationFrame(() => {
    if (!isLogsPageActive()) return;
    if (measureDashcamRouteHeights(host) && !dashcamState.scrollBusy) scheduleDashcamWindowRender();
    maybeLoadVisibleDashcamSegments(host);
  });
}

function renderDashcamRoute(route) {
  if (dashcamState.selectedRoute === route) renderDashcamDetail();
  const host = document.getElementById("dashcamRoutes");
  if (!host) return false;
  const routes = dashcamState.routes || [];
  const index = routes.findIndex((entry) => entry.route === route);
  if (index < 0) return false;

  const current = Array.from(host.querySelectorAll("[data-route-card]"))
    .find((node) => node.dataset.routeCard === route);
  if (!current) return false;

  const tpl = document.createElement("template");
  tpl.innerHTML = dashcamRouteCardHtml(routes[index], index, { animate: false });
  const nextMain = tpl.content.querySelector(".dashcam-route-main");
  const currentMain = current.querySelector(".dashcam-route-main");
  if (!nextMain || !currentMain) return false;

  currentMain.replaceWith(nextMain);
  current.dataset.renderKey = dashcamRouteRenderKey(routes[index]);
  hydrateLogsLazyImages(nextMain);
  requestAnimationFrame(() => {
    if (!isLogsPageActive()) return;
    if (measureDashcamRouteHeights(host)) scheduleDashcamWindowRender();
    maybeLoadVisibleDashcamSegments(host);
  });
  return true;
}

function updateDashcamRouteSelectionUi(route) {
  const host = document.getElementById(dashcamState.selectedRoute === route ? "dashcamDetail" : "dashcamRoutes");
  if (!host) return false;
  const entry = (dashcamState.routes || []).find((item) => item.route === route);
  if (!entry) return false;

  const card = Array.from(host.querySelectorAll("[data-route-card]"))
    .find((node) => node.dataset.routeCard === route);
  if (!card) return false;

  const selected = dashcamSelectedForRoute(entry);
  const segmentCount = dashcamSegmentCountForRoute(entry);
  const allSelected = segmentCount > 0 && selected.length === segmentCount;

  const countEl = card.querySelector(".dashcam-selection-count");
  if (countEl) countEl.textContent = getUIText("selected_count", "{count} selected", { count: selected.length });

  const selectBtn = card.querySelector('[data-action="select-route"]');
  if (selectBtn) {
    selectBtn.dataset.selected = allSelected ? "1" : "0";
    selectBtn.textContent = allSelected
      ? getUIText("deselect_all", "Deselect all")
      : getUIText("select_all", "Select all");
  }

  card.querySelectorAll('[data-action="upload-selected"], [data-action="upload-road-viewer"], [data-action="upload-road-viewer-new"]').forEach((button) => {
    button.disabled = selected.length === 0;
    if (button.dataset.action === "upload-road-viewer") button.hidden = selected.length === 0;
  });

  card.querySelectorAll('input[data-action="select-segment"]').forEach((input) => {
    const segment = input.dataset.segment || "";
    input.checked = dashcamState.selected.has(segment);
  });
  card.dataset.renderKey = dashcamRouteRenderKey(entry);

  return true;
}

function updateDashcamSegmentLoaderUi(route, loading = false) {
  const host = document.getElementById(dashcamState.selectedRoute === route ? "dashcamDetail" : "dashcamRoutes");
  const entry = (dashcamState.routes || []).find((item) => item.route === route);
  if (!host || !entry) return false;
  const card = Array.from(host.querySelectorAll("[data-route-card]"))
    .find((node) => node.dataset.routeCard === route);
  if (!card) return false;
  const loader = card.querySelector("[data-segment-loader]");
  if (!loader) return false;
  if (!dashcamRouteHasMoreSegments(entry)) {
    loader.remove();
    return true;
  }
  loader.classList.toggle("is-loading", Boolean(loading));
  return true;
}

function appendDashcamSegmentsToRoute(route, newSegments, startIndex = 0) {
  if (!newSegments.length) return false;
  const host = document.getElementById(dashcamState.selectedRoute === route ? "dashcamDetail" : "dashcamRoutes");
  const entry = (dashcamState.routes || []).find((item) => item.route === route);
  if (!host || !entry) return false;
  const card = Array.from(host.querySelectorAll("[data-route-card]"))
    .find((node) => node.dataset.routeCard === route);
  const list = card?.querySelector(".dashcam-segment-list");
  if (!card || !list) return false;

  const scrollTop = list.scrollTop;
  const wasScrollable = list.scrollHeight > list.clientHeight + 1;
  const wasNearBottom = wasScrollable && (list.scrollHeight - list.scrollTop - list.clientHeight <= 48);
  const isScrolling = Boolean(dashcamState.scrollBusy);
  rememberDashcamSegmentScroll(list);
  const compact = !isDashcamSplitMode();
  const template = document.createElement("template");
  // Don't animate tile entry while the user is actively scrolling — the
  // simultaneous animation + scrollTop adjustment is what causes "shake".
  const animate = !isScrolling;
  template.innerHTML = newSegments
    .map((segment, offset) => dashcamSegmentTileHtml(route, segment, startIndex + offset, { compact, animate, entry }))
    .join("");
  const loader = list.querySelector("[data-segment-loader]");
  list.insertBefore(template.content, loader || null);
  hydrateLogsLazyImages(list);
  updateDashcamRouteSelectionUi(route);
  updateDashcamSegmentLoaderUi(route, false);
  // Pin to bottom only when the user wasn't actively scrolling — otherwise
  // setting scrollTop fights inertia and produces a visible jump/shake.
  if (wasNearBottom && !isScrolling) {
    const nextTop = Math.max(0, list.scrollHeight - list.clientHeight);
    list.scrollTop = nextTop;
    rememberDashcamSegmentScroll(list);
  } else {
    // Preserve current position; browser will keep inertia smooth.
    list.scrollTop = scrollTop;
    rememberDashcamSegmentScroll(list);
  }
  card.dataset.renderKey = dashcamRouteRenderKey(entry);
  return true;
}

async function loadDashcamSegments(route) {
  if (!route || dashcamState.loadingSegments?.has(route)) return;
  const entry = (dashcamState.routes || []).find((item) => item.route === route);
  if (!entry || !dashcamRouteHasMoreSegments(entry)) return;
  const previousCount = dashcamSegmentsForRoute(entry).length;
  dashcamState.loadingSegments.add(route);
  markDashcamScrollBusy({ renderOnIdle: false });
  updateDashcamSegmentLoaderUi(route, true);

  try {
    const offset = dashcamSegmentNextOffset(entry);
    const json = await getJson(`/api/dashcam/segments/${encodeURIComponent(route)}?offset=${offset}&limit=${DASHCAM_SEGMENT_PAGE_SIZE}&sort=${dashcamSortDirection()}`);
    const current = (dashcamState.routes || []).find((item) => item.route === route);
    if (!current) return;
    const incoming = Array.isArray(json.segments) ? json.segments : [];
    const existing = new Set(dashcamSegmentsForRoute(current));
    const appended = incoming.filter((segment) => segment && !existing.has(segment));
    const previousStatus = roadViewerRenderKey(current);
    current.road_viewer = json.road_viewer;
    current.segmentFolders = mergeDashcamSegments(dashcamSegmentsForRoute(current), incoming);
    current.segmentTimes = { ...(current.segmentTimes || {}), ...(json.segmentTimes || {}) };
    current.segmentCount = Number.isFinite(Number(json.total)) ? Number(json.total) : dashcamSegmentCountForRoute(current);
    current.segmentsNextOffset = json.nextOffset == null ? current.segmentFolders.length : Number(json.nextOffset) || current.segmentFolders.length;
    current.segmentsHasMore = Boolean(json.hasMore);
    dashcamState.signature = dashcamRoutesSignature(dashcamState.routes);
    if (previousStatus !== roadViewerRenderKey({ ...current, segmentFolders: [...existing] })) {
      renderDashcamRoute(route);
    } else if (appended.length && appendDashcamSegmentsToRoute(route, appended, previousCount)) {
      return;
    }
  } catch (e) {
    if (isLogsPageActive()) {
      showAppToast(e.message || getUIText("dashcam_load_failed", "Failed to load dashcam list"), { tone: "error" });
    }
  } finally {
    dashcamState.loadingSegments.delete(route);
    updateDashcamSegmentLoaderUi(route, false);
    requestAnimationFrame(() => maybeLoadVisibleDashcamSegments());
  }
}

async function loadDashcamRoutes({ silent = false, append = false } = {}) {
  if (append && (!dashcamState.hasMore || dashcamState.loading || dashcamState.loadingMore)) return;
  const seq = ++dashcamState.loadSeq;
  if (append) {
    dashcamState.loadingMore = true;
    setDashcamLoadingMoreUi(true);
  } else if (!silent) {
    dashcamState.loading = true;
    dashcamState.loadingMore = false;
    setDashcamLoadingMoreUi(false);
    renderDashcamRoutes();
  }
  try {
    const offset = append ? (dashcamState.nextOffset || dashcamState.routes.length || 0) : 0;
    const currentCount = dashcamState.routes.length || 0;
    const routePageSize = dashcamRoutePageSize();
    const limit = append ? routePageSize : Math.max(routePageSize, currentCount || 0);
    const json = await getJson(`/api/dashcam/routes?offset=${offset}&limit=${limit}&segment_limit=${DASHCAM_SEGMENT_PAGE_SIZE}&sort=${dashcamSortDirection()}`);
    if (seq !== dashcamState.loadSeq) {
      if (append) {
        dashcamState.loadingMore = false;
        setDashcamLoadingMoreUi(false);
      }
      return;
    }
    if (!isLogsPageActive()) {
      dashcamState.loading = false;
      dashcamState.loadingMore = false;
      setDashcamLoadingMoreUi(false);
      return;
    }
    const incoming = Array.isArray(json.routes) ? json.routes : [];
    dashcamState.isOnroad = Boolean(json.isOnroad);
    dashcamState.driveStateUnavailable = Boolean(json.driveStateUnavailable);
    dashcamState.currentRoute = typeof json.currentRoute === "string" && json.currentRoute ? json.currentRoute : null;
    if (json.storage && typeof json.storage === "object") {
      dashcamState.storage = json.storage;
    } else if ("storage" in json) {
      dashcamState.storage = null;
    }
    renderDashcamStorage();
    const existingRoutes = new Map((dashcamState.routes || []).map((entry) => [entry.route, entry]));
    const nextIncoming = append ? incoming : incoming.map((entry) => mergeDashcamRoutePage(entry, existingRoutes.get(entry.route)));
    const routes = append
      ? dashcamState.routes.concat(nextIncoming.filter(entry => !existingRoutes.has(entry.route)))
      : nextIncoming;
    if (dashcamState.searchRoute && dashcamState.selectedRoute === dashcamState.searchRoute.route &&
        !routes.some(entry => entry.route === dashcamState.selectedRoute)) {
      routes.push(existingRoutes.get(dashcamState.selectedRoute) || dashcamState.searchRoute);
    }
    const nextSignature = dashcamRoutesSignature(routes);
    const hiddenLockedSegments = Number.isSafeInteger(json.hidden_locked_segments) && json.hidden_locked_segments > 0
      ? json.hidden_locked_segments : 0;
    const emptyReasonChanged = !routes.length && (dashcamState.loadError || hiddenLockedSegments !== dashcamState.hiddenLockedSegments);
    dashcamState.loadError = "";
    dashcamState.hiddenLockedSegments = hiddenLockedSegments;
    if (silent && nextSignature === dashcamState.signature && !emptyReasonChanged) {
      dashcamState.loading = false;
      dashcamState.loadingMore = false;
      dashcamState.total = Number.isFinite(Number(json.total)) ? Number(json.total) : routes.length;
      dashcamState.nextOffset = json.nextOffset == null ? routes.length : Number(json.nextOffset) || routes.length;
      dashcamState.hasMore = Boolean(json.hasMore);
      setDashcamLoadingMoreUi(false);
      return;
    }
    const validRoutes = new Set(routes.map((entry) => entry.route));
    const validSegments = new Set(routes.flatMap((entry) => dashcamSegmentsForRoute(entry)));
    dashcamState.expanded = new Set(Array.from(dashcamState.expanded).filter((route) => validRoutes.has(route)));
    dashcamState.selected = new Set(Array.from(dashcamState.selected).filter((segment) => validSegments.has(segment)));
    dashcamState.routeHeights = Object.fromEntries(
      Object.entries(dashcamState.routeHeights || {}).filter(([route]) => validRoutes.has(route))
    );
    dashcamState.segmentScrollTops = Object.fromEntries(
      Object.entries(dashcamState.segmentScrollTops || {}).filter(([route]) => validRoutes.has(route))
    );
    dashcamState.routes = routes;
    dashcamState.signature = nextSignature;
    dashcamState.total = Number.isFinite(Number(json.total)) ? Number(json.total) : routes.length;
    dashcamState.nextOffset = json.nextOffset == null ? routes.length : Number(json.nextOffset) || routes.length;
    dashcamState.hasMore = Boolean(json.hasMore);
    dashcamState.loading = false;
    dashcamState.loadingMore = false;
    setDashcamLoadingMoreUi(false);
    renderDashcamRoutes({ animate: append });
    if (!silent && logsScrollTops.dashcam === 0) restoreLogsScrollTop("dashcam", { reset: true });
    requestAnimationFrame(() => {
      maybeLoadMoreDashcamRoutes();
      maybeLoadVisibleDashcamSegments();
    });
  } catch (e) {
    if (seq !== dashcamState.loadSeq) {
      if (append) {
        dashcamState.loadingMore = false;
        setDashcamLoadingMoreUi(false);
      }
      return;
    }
    dashcamState.loading = false;
    dashcamState.loadingMore = false;
    setDashcamLoadingMoreUi(false);
    if (isLogsPageActive() && (!silent || !dashcamState.routes.length)) {
      dashcamState.loadError = `${getUIText("dashcam_load_failed", "Failed to load dashcam list")}: ${e.message || e}`;
      if (!dashcamState.routes.length) renderDashcamRoutes({ animate: false });
      else setDashcamStatus(dashcamState.loadError, "error");
    }
  }
}

function startDashcamAutoRefresh() {
  if (dashcamState.refreshTimer) return;
  dashcamState.refreshTimer = window.setInterval(() => {
    if (CURRENT_PAGE !== "logs" || dashcamState.scrollBusy) return;
    if (logsActiveTab === "screen") loadScreenrecordVideos({ silent: true }).catch(() => {});
    else if (!dashcamState.loading && !dashcamState.loadingMore && !dashcamState.loadingSegments?.size) {
      loadDashcamRoutes({ silent: true }).catch(() => {});
    }
  }, 10000);
}

function markDashcamScrollBusy(options = {}) {
  const renderOnIdle = options.renderOnIdle !== false;
  dashcamState.scrollBusy = true;
  if (dashcamState.scrollTimer) window.clearTimeout(dashcamState.scrollTimer);
  dashcamState.scrollTimer = window.setTimeout(() => {
    dashcamState.scrollBusy = false;
    if (renderOnIdle && isLogsPageActive() && logsActiveTab === "dashcam") {
      const host = getLogsScroller("dashcam");
      if (dashcamWindowNeedsRender(host)) scheduleDashcamWindowRender();
    }
  }, 380);
}

function openDashcamPlayer(route, segment) {
  const entry = (dashcamState.routes || []).find((item) => item.route === route);
  const orderedSegments = mergeDashcamSegments(dashcamSegmentsForRoute(entry), [], "asc");
  const readState = selectDashcamReadSegment(segment).state;
  const time = dashcamSegmentTime(entry, segment);
  const endEpoch = Number(time?.endEpoch || 0);
  const initialSubtitle = formatDashcamTimeRange(time?.startEpoch, endEpoch);
  const playerController = openLogsVideoPlayer(
    `${dashcamRouteTitle(route)} · ${getUIText("segment_label", "Segment")} ${dashcamSegmentIndex(segment)}`,
    dashcamApiPath("video", segment),
    {
      kind: "dashcam",
      currentGroup: dashcamPlayerGroup(entry, route),
      segments: dashcamPlayerSegments(entry, route, orderedSegments),
      activeSegment: segment,
      previousSegment: readState.previousSegment,
      subtitle: initialSubtitle,
      subtitleForSegmentDuration: (target, duration) => {
        const targetTime = dashcamSegmentTime(entry, target);
        const targetEndEpoch = Number(targetTime?.endEpoch || 0);
        const targetSubtitle = formatDashcamTimeRange(targetTime?.startEpoch, targetEndEpoch);
        const seconds = Number(duration || 0);
        if (!Number.isFinite(seconds) || seconds <= 0 || targetEndEpoch <= 0) return targetSubtitle;
        return formatDashcamTimeRange(targetEndEpoch - seconds, targetEndEpoch);
      },
      onSegmentSend: (target) => uploadDashcamSegments([target], {
        showProgress: true,
        showResult: true,
        showSuccessToast: false,
      }),
      onSegmentRoadViewerSend: (target, { close } = {}) => {
        close?.();
        return startRoadViewerTransfer([target], { onlyUnuploaded: false, title: getUIText("rv_send_selection", "Send selection") });
      },
      onSegmentMenu: (target, { close } = {}) => {
        return showDashcamSegmentMenu(route, target, { activePlayerClose: close });
      },
      onSegmentChange: (target) => {
        selectDashcamReadSegment(target);
      },
      onClose: () => {
        finishDashcamReadSegment();
      },
    },
  );
  fetchAllDashcamSegmentNames(route).then((allSegments) => {
    if (!playerController?.isOpen?.()) return;
    const currentEntry = (dashcamState.routes || []).find((item) => item.route === route) || entry;
    const completeSegments = mergeDashcamSegments(allSegments, orderedSegments, "asc");
    playerController.updateSegments?.(dashcamPlayerSegments(currentEntry, route, completeSegments));
  }).catch(() => {});
}

dashcamReadStateStore.subscribe(syncDashcamSegmentReadStatusUi);

async function openDashcamDriveReplay(route, segment) {
  const requestId = ++dashcamState.replayLoadSeq;
  const replay = window.CarrotVisionReplay;
  if (!replay?.start) {
    showAppToast(getUIText("replay_unavailable", "Drive replay is not available in this browser."), { tone: "error" });
    return;
  }
  const entry = (dashcamState.routes || []).find((item) => item.route === route);
  const segments = mergeDashcamSegments(dashcamSegmentsForRoute(entry), [], "asc");
  const titleForSegment = (target) => formatDashcamReplayTitle(entry, target);
  const startPromise = replay.start({
    route,
    segment,
    segments,
    title: titleForSegment(segment),
    titleForSegment,
  });
  fetchAllDashcamSegmentNames(route).then((allSegments) => {
    if (requestId !== dashcamState.replayLoadSeq || !replay.isActive?.()) return;
    replay.updateSegments?.(mergeDashcamSegments(allSegments, [], "asc"), route);
  }).catch(() => {});
  await startPromise;
}

function dashcamUploadSummaryLabel(stats) {
  const fileCount = Number(stats?.files || 0);
  const bytes = Number(stats?.bytes || 0);
  const fileLabel = fileCount > 0
    ? getUIText("upload_file_count", "{count} files", { count: fileCount })
    : getUIText("upload_files_unknown", "files unknown");
  const sizeLabel = bytes > 0 ? formatLogBytes(bytes) : getUIText("upload_size_unknown", "size unknown");
  return `${fileLabel} · ${sizeLabel}`;
}

function roadViewerSkippedText(skipped) {
  return getUIText("rv_skipped_segments", "{count} segments that are still recording or have a missing or unreadable log are left out.", {
    count: skipped.length,
  });
}

function roadViewerSkippedHtml(skipped) {
  if (!Array.isArray(skipped) || !skipped.length) return "";
  const names = skipped.map((item) => item?.segment).filter(Boolean).join(", ");
  return `<p>${escapeHtml(roadViewerSkippedText(skipped))}</p><p style="opacity:.75;font-size:.9em;word-break:break-all">${escapeHtml(names)}</p>`;
}

function dashcamUploadConfirmHtml(stats) {
  const segmentCountLabel = getUIText("upload_segment_count", "{count} segments", {
    count: Number(stats?.segments || 0),
  });
  const qcameraLabel = getUIText("upload_kind_count", "{name} {count}", {
    name: "qcamera",
    count: Number(stats?.qcamera || 0),
  });
  const rlogLabel = getUIText("upload_kind_count", "{name} {count}", {
    name: "rlog",
    count: Number(stats?.rlog || 0),
  });
  const otherCount = Number(stats?.files || 0) - Number(stats?.qcamera || 0) - Number(stats?.rlog || 0);
  const kindsLabel = `${qcameraLabel} · ${rlogLabel}` + (otherCount > 0
    ? ` · ${getUIText("upload_other_count", "Other {count}", { count: otherCount })}` : "");
  const totalCountLabel = getUIText("upload_total_count", "{count} files total", {
    count: Number(stats?.files || 0),
  });
  const bytes = Number(stats?.bytes || 0);
  const sizeLabel = bytes > 0 ? formatLogBytes(bytes) : getUIText("upload_size_unknown", "size unknown");
  return roadViewerSkippedHtml(stats?.skipped) + `<section class="app-dialog__uploadBrief" aria-label="${escapeHtml(getUIText("upload_summary_label", "Upload summary"))}">
    <div class="app-dialog__uploadBriefCopy">
      <strong class="app-dialog__uploadBriefTitle">${escapeHtml(segmentCountLabel)}</strong>
      <span class="app-dialog__uploadBriefKinds">${escapeHtml(kindsLabel)}</span>
    </div>
    <div class="app-dialog__uploadBriefAmount">
      <strong>${escapeHtml(sizeLabel)}</strong>
      <span>${escapeHtml(totalCountLabel)}</span>
    </div>
  </section>`;
}

function dashcamUploadResultHtml(result) {
  const results = Array.isArray(result?.results) ? result.results : [];
  const stats = dashcamUploadStats(results);
  const failedResults = results.filter((item) => item?.ok !== true);
  const visibleResults = results.length <= DASHCAM_UPLOAD_RESULT_VISIBLE_LIMIT
    ? results
    : failedResults.slice(0, DASHCAM_UPLOAD_RESULT_VISIBLE_LIMIT);
  const hiddenFailureCount = Math.max(0, failedResults.length - visibleResults.length);
  const segmentRows = visibleResults
    .map((item) => {
      const ok = item?.ok === true;
      const status = ok
        ? getUIText("upload_status_complete", "Complete")
        : result.target === "road_viewer" && item.transferred
          ? getUIText("rv_pending_registration", "Waiting for this segment to be verified and registered")
          : getUIText("upload_status_failed", "Failed");
      return `<div class="app-dialog__metaResult">
        <code class="app-dialog__metaCode">${escapeHtml(String(item?.segment || ""))}</code>
        <span class="app-dialog__metaState" data-tone="${ok ? "success" : "error"}">${escapeHtml(status)}</span>
      </div>`;
    })
    .join("");
  const overflowRow = hiddenFailureCount > 0
    ? `<div class="app-dialog__metaOverflow">${escapeHtml(getUIText("upload_more_failed", "{count} more failed", {
      count: hiddenFailureCount,
    }))}</div>`
    : "";
  const resultList = segmentRows || overflowRow
    ? `<div class="app-dialog__metaResultList">${segmentRows}${overflowRow}</div>`
    : "";
  const qcameraLabel = getUIText("upload_kind_count", "{name} {count}", {
    name: "qcamera",
    count: Number(stats.qcamera || 0),
  });
  const rlogLabel = getUIText("upload_kind_count", "{name} {count}", {
    name: "rlog",
    count: Number(stats.rlog || 0),
  });
  const unconfirmed = Number(result?.unconfirmed_files) || 0;
  return `<div class="app-dialog__metaList">
    ${unconfirmed ? `<div class="app-dialog__metaLine">${escapeHtml(getUIText("rv_files_unconfirmed", "Road Viewer did not confirm {count} files. They remain unsent.", { count: unconfirmed }))}</div>` : ""}
    <div class="app-dialog__metaLine">${escapeHtml(getUIText("upload_complete_count", "Upload complete {uploaded}/{total}", {
      uploaded: Number(result?.uploaded || 0),
      total: Number(result?.total || 0),
    }))}</div>
    ${result.target === "road_viewer" && result.error ? `<p>${escapeHtml(roadViewerError(result.error))}</p><p>${escapeHtml(getUIText("rv_retry_hint", "Completed segments are kept. Retry resumes unfinished segments from received offsets. Each segment is verified and registered separately."))}</p>` : ""}
    ${resultList}
    <div class="app-dialog__metaSummary">
      <span>${escapeHtml(qcameraLabel)}</span>
      <span>${escapeHtml(rlogLabel)}</span>
      <strong>${escapeHtml(dashcamUploadSummaryLabel(stats))}</strong>
    </div>
  </div>`;
}

async function showDashcamUploadResult(result) {
  const selected = await openAppDialog({
    mode: "choice",
    choices: result.retry_job_id ? [{ label: getUIText("rv_retry", "Resume upload"), value: "retry" }] : [],
    title: getUIText("log_upload_result", "Upload Result"),
    html: true,
    messageHtml: dashcamUploadResultHtml(result),
    showCancel: false,
    copyText: result?.target === "road_viewer" ? "" : String(result?.shareText || result?.message || "").trim(),
    copyLabel: getUIText("copy", "Copy"),
  });
  if (selected === "retry") await uploadDashcamSegments(result.results.map((item) => item.segment), {
    destination: "road_viewer", retryJobId: result.retry_job_id, confirm: false,
  });
}

function makeDashcamUploadCanceledError() {
  const error = new Error(getUIText("upload_canceled", "Upload canceled"));
  error.name = "DashcamUploadCanceled";
  return error;
}

function isDashcamUploadCanceledError(error) {
  return error?.name === "DashcamUploadCanceled" || /cancell?ed/i.test(String(error?.message || ""));
}

async function cancelDashcamUploadJob(jobId) {
  if (!jobId) return null;
  return postJson("/api/dashcam/upload/cancel", { id: jobId });
}

const DASHCAM_UPLOAD_PHASE_TEXT = Object.freeze({
  queued: ["upload_phase_queued", "Waiting to upload"],
  preparing: ["upload_phase_preparing", "Preparing files"],
  uploading: ["upload_phase_uploading", "Uploading files"],
  notifying: ["upload_phase_notifying", "Sending completion notice"],
  canceling: ["upload_phase_canceling", "Canceling upload"],
  complete: ["upload_phase_complete", "Upload complete"],
  canceled: ["upload_phase_canceled", "Upload canceled"],
  failed: ["upload_phase_failed", "Upload failed"],
});

function dashcamUploadPhaseLabel(phase, status = "") {
  let normalized = String(phase || "").trim().toLowerCase();
  if (!DASHCAM_UPLOAD_PHASE_TEXT[normalized]) {
    normalized = status === "failed"
      ? "failed"
      : status === "canceled"
        ? "canceled"
        : status === "done"
          ? "complete"
          : "uploading";
  }
  const [key, fallback] = DASHCAM_UPLOAD_PHASE_TEXT[normalized];
  return getUIText(key, fallback);
}

function dashcamUploadEtaLabel(snapshot) {
  const eta = dashcamUploadEta(snapshot);
  if (!eta) return "";
  const time = eta.hours > 0
    ? getUIText("upload_eta_hours", "{hours}h {minutes}m", eta)
    : eta.minutes > 0
      ? eta.seconds > 0
        ? getUIText("upload_eta_minutes", "{minutes}m {seconds}s", eta)
        : getUIText("upload_eta_minutes_only", "{minutes}m", eta)
      : getUIText("upload_eta_seconds", "{seconds}s", eta);
  return getUIText("upload_eta", "about {time} left", { time });
}

function dashcamUploadRecoveryLabel(recovery) {
  const network = getUIText("upload_retry_reason_network", "network");
  const reason = recovery.reason
    ? getUIText(`upload_retry_reason_${recovery.reason}`, network)
    : network;
  return getUIText("upload_recovering", "Reconnecting (retry {count} · {reason})", { count: recovery.attempt, reason });
}

function dashcamUploadProgressView(snapshot = {}, totalFallback = 0, stats = null, stateOverride = null) {
  const current = Math.max(0, Number(snapshot.step_current || 0));
  const total = Math.max(0, Number(snapshot.step_total || totalFallback || 0));
  const phase = String(snapshot.phase || "preparing").trim().toLowerCase();
  const progressState = stateOverride || dashcamUploadProgressState(snapshot);
  const showSegmentCount = total > 0 && (phase === "queued" || phase === "preparing" || phase === "uploading" || phase === "notifying");
  const segmentLabel = showSegmentCount
    ? getUIText("upload_segment_progress", "Segments {current}/{total}", { current, total })
    : "";
  const message = [
    dashcamUploadPhaseLabel(phase, snapshot.status),
    segmentLabel,
  ].filter(Boolean).join(" · ");
  const bytesCurrent = Math.max(0, Number(snapshot.bytes_current || 0));
  const bytesTotal = Math.max(0, Number(snapshot.bytes_total || stats?.bytes || 0));
  const bytesPerSecond = dashcamUploadSpeed(snapshot); // windowed wall-clock speed; bytes_per_second burst fallback
  const isPreparing = phase === "queued" || phase === "preparing";
  let summary = stats ? dashcamUploadSummaryLabel(stats) : getUIText("loading", "Loading...");
  if (!isPreparing && bytesTotal > 0) {
    summary = `${formatLogBytes(Math.min(bytesCurrent, bytesTotal))} / ${formatLogBytes(bytesTotal)}`;
    if (bytesPerSecond > 0) summary += ` · ${formatLogBytes(bytesPerSecond)}/s`;
    const recovery = dashcamUploadRecovery(snapshot);
    const status = recovery ? dashcamUploadRecoveryLabel(recovery) : dashcamUploadEtaLabel(snapshot);
    if (status) summary += ` · ${status}`;
  }
  return {
    message,
    progressState,
    summary,
  };
}

function openDashcamUploadProgress(total, stats = null, options = {}) {
  const openedAt = Date.now();
  const model = createDashcamUploadProgressModel();
  const initialSnapshot = {
    phase: "queued",
    step_current: 0,
    step_total: total,
    progress: 0,
  };
  const initialState = model.update(initialSnapshot);
  const initial = dashcamUploadProgressView(
    initialSnapshot,
    total,
    stats,
    initialState.progressState,
  );
  let view = {
    message: initial.message,
    progressState: initial.progressState,
    summary: initial.summary,
  };
  let waitingForConnection = false;
  let cancelHandler = typeof options.onCancel === "function" ? options.onCancel : null;
  let canceling = false;
  let closed = false;
  let dialog = null;
  let controller = null;

  const shownSummary = () => (waitingForConnection
    ? getUIText("upload_waiting_connection", "Waiting for connection...")
    : view.summary);
  const isShown = () => Boolean(dialog?.isOpen?.());

  // Cancel is the only way to stop the job, so confirm it first. The confirm
  // replaces the progress dialog; show it again whichever way the user answers.
  async function confirmCancel() {
    const ok = await appConfirm(getUIText(
      "upload_cancel_confirm",
      "Cancel the upload? Segments already sent are kept.",
    ), {
      title: getUIText("log_uploading", "Uploading logs"),
      confirmLabel: getUIText("upload_cancel_action", "Cancel upload"),
      cancelLabel: getUIText("upload_keep_going", "Keep uploading"),
    });
    if (closed) return;
    show();
    if (!ok || !cancelHandler) return;
    canceling = true;
    dialog?.setCanceling(true);
    try {
      await cancelHandler();
    } catch (error) {
      canceling = false;
      dialog?.setCanceling(false);
      showAppToast(error?.message || String(error), { tone: "error", duration: 3600 });
    }
  }

  function show() {
    if (closed || isShown()) return;
    const current = openAppProgressDialog({
      title: getUIText("log_uploading", "Uploading logs"),
      message: view.message,
      progressState: view.progressState,
      progressLabel: getUIText("upload_progress_label", "Upload progress"),
      summary: shownSummary(),
      cancelLabel: options.cancelLabel || getUIText("cancel", "Cancel"),
      backgroundLabel: getUIText("hybrid_background", "Run in background"),
      cancelingLabel: getUIText("upload_canceling", "Canceling..."),
      onCancel: cancelHandler ? confirmCancel : null,
      dismissToBackground: true,
    });
    dialog = current;
    if (canceling) current.setCanceling(true);
    current.completion.then(() => {
      if (dialog === current) syncDashcamUploadBanner();
    });
    syncDashcamUploadBanner();
  }

  function render() {
    dialog?.setMessage(view.message);
    dialog?.setProgressState(view.progressState);
    dialog?.setSummary(shownSummary());
  }

  controller = Object.freeze({
    isShown,
    show,
    setCancelHandler(handler) {
      cancelHandler = typeof handler === "function" ? handler : null;
      dialog?.setCancelHandler(cancelHandler ? confirmCancel : null);
    },
    setCanceling(active) {
      canceling = Boolean(active);
      dialog?.setCanceling(canceling);
    },
    setMessage(value) {
      view = { ...view, message: value };
      render();
    },
    setProgressState(value) {
      view = { ...view, progressState: value };
      render();
    },
    setWaitingForConnection(active) {
      if (waitingForConnection === Boolean(active)) return;
      waitingForConnection = Boolean(active);
      render();
    },
    update(snapshot, totalFallback = total) {
      const modelState = model.update(snapshot);
      if (!modelState.accepted) return;
      view = dashcamUploadProgressView(
        snapshot,
        totalFallback,
        stats,
        modelState.progressState,
      );
      render();
    },
    setSummary(nextStats) {
      const summary = typeof nextStats === "string"
        ? nextStats
        : nextStats
          ? dashcamUploadSummaryLabel(nextStats)
          : "";
      view = { ...view, summary };
      render();
    },
    async settle() {
      const remaining = DASHCAM_UPLOAD_PROGRESS_MIN_VISIBLE_MS - (Date.now() - openedAt);
      if (remaining > 0) await waitMs(remaining);
      await waitMs(DASHCAM_UPLOAD_PROGRESS_FINISH_HOLD_MS);
    },
    close() {
      closed = true;
      if (dashcamUploadProgress === controller) dashcamUploadProgress = null;
      syncDashcamUploadBanner();
      return dialog?.close() ?? Promise.resolve(true);
    },
  });
  dashcamUploadProgress = controller;
  show();
  return controller;
}

// One-line "Uploading - View" banner on the Logs page while the progress
// dialog of a running upload is hidden.
function syncDashcamUploadBanner() {
  const progress = dashcamUploadProgress;
  const visible = Boolean(progress && !progress.isShown());
  if (!visible) {
    if (dashcamUploadBanner) dashcamUploadBanner.hidden = true;
    return;
  }
  if (!dashcamUploadBanner) {
    const anchor = document.querySelector?.("#pageLogs .logs-tabbar");
    if (!anchor?.parentNode) return;
    const banner = document.createElement("button");
    banner.type = "button";
    banner.className = "logs-upload-banner";
    banner.addEventListener("click", () => dashcamUploadProgress?.show());
    anchor.parentNode.insertBefore(banner, anchor.nextSibling);
    dashcamUploadBanner = banner;
  }
  dashcamUploadBanner.textContent = getUIText("upload_running_banner", "Upload in progress \u00b7 View");
  dashcamUploadBanner.hidden = false;
}

function showDashcamUploadProgressIfRunning() {
  if (!dashcamUploadProgress) return false;
  dashcamUploadProgress.show();
  return true;
}

function rememberDashcamUploadJob(jobId) {
  dashcamUploadActiveJobId = jobId || null;
  try {
    if (jobId) localStorage.setItem(DASHCAM_UPLOAD_JOB_STORAGE_KEY, jobId);
  } catch {}
}

function clearRememberedDashcamUploadJob(jobId = null) {
  if (!jobId || dashcamUploadActiveJobId === jobId) dashcamUploadActiveJobId = null;
  try {
    const saved = localStorage.getItem(DASHCAM_UPLOAD_JOB_STORAGE_KEY);
    if (!jobId || saved === jobId) localStorage.removeItem(DASHCAM_UPLOAD_JOB_STORAGE_KEY);
  } catch {}
}

function getRememberedDashcamUploadJob() {
  try {
    return localStorage.getItem(DASHCAM_UPLOAD_JOB_STORAGE_KEY) || "";
  } catch {
    return "";
  }
}

async function fetchDashcamUploadJobSnapshot(jobId) {
  const controller = typeof AbortController === "function" ? new AbortController() : null;
  const timer = controller ? setTimeout(() => controller.abort(), DASHCAM_UPLOAD_POLL_TIMEOUT_MS) : null;
  try {
    const snapshot = await requestJson(`/api/dashcam/upload/job?id=${encodeURIComponent(jobId)}`, {
      cache: "no-store",
      ...(controller ? { signal: controller.signal } : {}),
    });
    if (snapshot.done && snapshot.result?.target === "road_viewer") {
      window.dispatchEvent(new Event("carrot:roadviewercomplete"));
    }
    return snapshot;
  } finally {
    if (timer) clearTimeout(timer);
  }
}

function dashcamUploadPollOptions(progress) {
  return {
    wait: waitMs,
    waitRetry: (ms) => waitUntilVisibleOrTimeout(ms),
    onRetry: () => progress?.setWaitingForConnection?.(true),
    onRecovered: () => progress?.setWaitingForConnection?.(false),
  };
}

async function pollDashcamUploadJob(jobId, progress, totalFallback = 0) {
  const snapshot = await pollUploadJobSnapshots(() => fetchDashcamUploadJobSnapshot(jobId), {
    ...dashcamUploadPollOptions(progress),
    intervalMs: DASHCAM_UPLOAD_POLL_INTERVAL_MS,
    onSnapshot: (snapshot) => progress.update(snapshot, totalFallback),
  });

  if (snapshot.status === "canceled" || snapshot.result?.canceled) {
    throw makeDashcamUploadCanceledError();
  }
  const result = snapshot?.result || {};
  if (!result || !Array.isArray(result.results)) {
    const error = new Error(snapshot?.error || getUIText("error", "Error"));
    error.uploadJobFinished = true;
    throw error;
  }
  return result;
}

// Forget the remembered job only on a definite end: canceled, finished, or a
// final server answer such as 404. A lost connection keeps it resumable.
function shouldForgetDashcamUploadJob(error) {
  return isDashcamUploadCanceledError(error)
    || error?.uploadJobFinished === true
    || !isUploadPollRetryableError(error);
}

async function resumeDashcamUploadJobIfNeeded(options = {}) {
  if (dashcamUploadResumePromise) return dashcamUploadResumePromise;
  const jobId = getRememberedDashcamUploadJob();
  const force = options.force === true;
  if (!jobId || (!force && jobId === dashcamUploadActiveJobId)) return null;

  dashcamUploadResumePromise = (async () => {
    let snapshot = null;
    try {
      // Keep retrying while the device is unreachable; only a definite
      // answer (404 unknown job) forgets the remembered id.
      snapshot = await fetchUploadSnapshotWithRetry(
        () => fetchDashcamUploadJobSnapshot(jobId),
        dashcamUploadPollOptions(null),
      );
    } catch {
      clearRememberedDashcamUploadJob(jobId);
      dashcamUploadResumePromise = null;
      return null;
    }

    if (snapshot.done) {
      clearRememberedDashcamUploadJob(jobId);
      if (snapshot.result?.results) await showDashcamUploadResult(snapshot.result);
      dashcamUploadResumePromise = null;
      return snapshot.result || null;
    }

    rememberDashcamUploadJob(jobId);
    const total = Number(snapshot.step_total || 0);
    let cancelRequested = false;
    const progress = openDashcamUploadProgress(total, null, {
      onCancel: async () => {
        cancelRequested = true;
        const cancelSnapshot = await cancelDashcamUploadJob(jobId);
        progress.update(cancelSnapshot, total);
      },
    });
    let activityId = typeof beginAppActivity === "function"
      ? beginAppActivity("logs", getUIText("log_uploading", "Uploading logs"))
      : null;

    try {
      progress.update(snapshot, total);
      const result = await pollDashcamUploadJob(jobId, progress, total);
      clearRememberedDashcamUploadJob(jobId);
      const resultStats = dashcamUploadStats(result.results || []);
      progress.update({
        phase: result.ok ? "complete" : "failed",
        status: result.ok ? "done" : "failed",
        step_current: Number(result.uploaded || 0),
        step_total: Number(result.total || total),
        progress: result.ok ? 100 : null,
        bytes_current: result.target === "road_viewer" ? result.bytes_received : resultStats.bytes,
        bytes_total: resultStats.bytes,
      }, total);
      progress.setSummary(resultStats);
      await progress.settle();
      showAppToast(getUIText("upload_complete_count", "Upload complete {uploaded}/{total}", {
        uploaded: result.uploaded || 0,
        total: result.total || total,
      }), { tone: result.ok ? "default" : "error", duration: 3600 });
      await progress.close();
      if (activityId && typeof endAppActivity === "function") {
        endAppActivity(activityId);
        activityId = null;
      }
      await showDashcamUploadResult(result);
      return result;
    } catch (e) {
      progress.close();
      if (shouldForgetDashcamUploadJob(e)) clearRememberedDashcamUploadJob(jobId);
      if (isDashcamUploadCanceledError(e)) {
        showAppToast(getUIText("upload_canceled", "Upload canceled"), { duration: 2600 });
      } else {
        showAppToast(`${getUIText("log_upload", "Upload Logs")} ${getUIText("error", "Error")}: ${e.message || e}`, { tone: "error", duration: 4200 });
      }
      return null;
    } finally {
      if (activityId && typeof endAppActivity === "function") endAppActivity(activityId);
      if (dashcamUploadActiveJobId === jobId) dashcamUploadActiveJobId = null;
      dashcamUploadResumePromise = null;
    }
  })();

  return dashcamUploadResumePromise;
}

function showRoadViewerSelectionResult(result) {
  const unavailable = result.skipped?.length ? roadViewerSkippedText(result.skipped) : "";
  const message = result.already_all_uploaded
    ? getUIText("rv_all_uploaded", "All selected files have already been sent to Road Viewer.")
    : result.queued_segments > 0
      ? getUIText("rv_queued_unuploaded", "Skipping {skipped} sent segments · Sending {queued} unsent segments", {
          skipped: Number(result.skipped_segments) || 0, queued: result.queued_segments,
        })
      : "";
  if (message || unavailable) showAppToast([message, unavailable].filter(Boolean).join(" · "), { duration: 4200 });
}

async function startRoadViewerTransfer(source, { onlyUnuploaded = true, scope = getUIText("rv_send_selection", "Send selection"), title } = {}) {
  if (showDashcamUploadProgressIfRunning()) return;
  const reviewed = await chooseRoadViewerVideos(source, { initialOnlyUnuploaded: onlyUnuploaded, fixedScope: scope, title });
  if (!reviewed) return;
  const result = await uploadDashcamSegments(reviewed.segments, {
    destination: "road_viewer", onlyUnuploaded, confirm: false, reviewed,
  });
  if (result?.already_all_uploaded) showRoadViewerSelectionResult(result);
}

async function uploadDashcamSegments(segments, options = {}) {
  const roadViewer = options.destination === "road_viewer";
  let onlyUnuploaded = roadViewer && (options.onlyUnuploaded ?? !options.retryJobId);
  const api = roadViewer ? "/api/road-viewer" : "/api/dashcam/upload";
  if (dashcamUploadActiveJobId) {
    if (showDashcamUploadProgressIfRunning()) return;
    showAppToast(getUIText("upload_already_running", "Upload already running."), { tone: "error", duration: 3200 });
    return;
  }
  if (getRememberedDashcamUploadJob()) {
    resumeDashcamUploadJobIfNeeded().catch(() => {});
    return;
  }

  let targets = Array.from(new Set(segments || [])).filter(Boolean);
  if (!targets.length) {
    showAppToast(getUIText("no_selected_segments", "No segments selected."), { tone: "error" });
    return;
  }
  if (roadViewer && !options.reviewed && !await ensureRoadViewerConnection()) return;
  let uploadStats = {
    segments: targets.length,
    segmentNames: targets,
    files: 0,
    qcamera: 0,
    rlog: 0,
    bytes: 0,
  };
  let includeAllFiles = false;
  const roadViewerOptions = roadViewer ? { only_unuploaded: onlyUnuploaded } : {};
  if (roadViewer && options.reviewed) {
    const { summary, include_front, include_wide } = options.reviewed;
    Object.assign(roadViewerOptions, { include_front, include_wide });
    uploadStats = dashcamUploadStats(summary?.summaries || []);
    uploadStats.skipped = summary?.skipped || [];
  } else if (roadViewer && options.confirm !== false) {
    const choice = await chooseRoadViewerVideos(targets, { initialOnlyUnuploaded: onlyUnuploaded });
    if (!choice) return;
    const { summary, ...videos } = choice;
    onlyUnuploaded = videos.only_unuploaded;
    Object.assign(roadViewerOptions, videos);
    uploadStats = dashcamUploadStats(summary.summaries);
    if (summary.skipped?.length) {
      uploadStats.skipped = summary.skipped;
      targets = summary.summaries.map(item => item.segment);
      if (!targets.length) return;
    }
  } else if (options.confirm !== false) {
    const scope = await openAppDialog({
      mode: "choice",
      title: getUIText("log_upload", "Upload Logs"),
      message: getUIText("upload_scope_help", "Choose which files to send. All files includes ecamera, fcamera and other files in the selected folders, and may take longer."),
      choiceLayout: "list",
      choices: [
        { label: getUIText("upload_scope_default", "Default: qcamera + rlog"), value: "default", current: true },
        { label: getUIText("upload_scope_all", "All files in selected folders"), value: "all" },
      ],
    });
    if (scope !== "default" && scope !== "all") return;
    includeAllFiles = scope === "all";
    try {
      const summary = await postJson(`${api}/summary`, { segments: targets, includeAllFiles });
      if (!Array.isArray(summary?.summaries) || summary.summaries.length !== targets.length) {
        throw new Error(getUIText("upload_summary_unavailable", "Upload information is unavailable."));
      }
      uploadStats = dashcamUploadStats(summary.summaries);
    } catch (error) {
      showAppToast(`${getUIText("log_upload", "Upload Logs")} ${getUIText("error", "Error")}: ${roadViewer ? roadViewerError(error) : error?.message || error}`, {
        tone: "error",
        duration: 4200,
      });
      return;
    }
    const ok = await appConfirm("", {
      title: roadViewer ? getUIText("rv_send", "Send to Road Viewer") : getUIText("log_upload", "Upload Logs"),
      html: true,
      messageHtml: dashcamUploadConfirmHtml(uploadStats),
      confirmLabel: getUIText("upload_send", "Send"),
    });
    if (!ok) return;
  }
  const silentProgress = {
    setCancelHandler() {},
    setCanceling() {},
    setMessage() {},
    setProgressState() {},
    update(snapshot) { options.onProgress?.(snapshot); },
    setSummary() {},
    settle() {
      return Promise.resolve();
    },
    close() {
      return Promise.resolve();
    },
  };
  let cancelRequested = false;
  const progress = options.showProgress === false
    ? silentProgress
    : openDashcamUploadProgress(targets.length, uploadStats, {
      onCancel: async () => {
        cancelRequested = true;
        if (jobId) {
          const cancelSnapshot = await cancelDashcamUploadJob(jobId);
          progress.update(cancelSnapshot, targets.length);
        } else {
          progress.update({
            phase: "canceling",
            step_current: 0,
            step_total: targets.length,
            progress: null,
          }, targets.length);
        }
      },
    });
  let activityId = options.showProgress !== false && typeof beginAppActivity === "function"
    ? beginAppActivity("logs", getUIText("log_uploading", "Uploading logs"))
    : null;
  let jobId = null;
  try {
    progress.update({
      phase: "preparing",
      step_current: 0,
      step_total: targets.length,
      progress: null,
    }, targets.length);
    if (cancelRequested) throw makeDashcamUploadCanceledError();
    const started = await postJson(`${api}/start`, { segments: targets, ...(!roadViewer ? { includeAllFiles } : roadViewerOptions), ...(options.retryJobId ? { retry_job_id: options.retryJobId } : {}) });
    if (onlyUnuploaded) {
      if (options.showProgress !== false) showRoadViewerSelectionResult(started);
      const selection = new Set(targets);
      for (const segment of selection) dashcamState.selected.delete(segment);
      for (const entry of dashcamState.routes || []) {
        if (dashcamSegmentsForRoute(entry).some((segment) => selection.has(segment))) {
          updateDashcamRouteSelectionUi(entry.route);
        }
      }
      if (!started.queued_segments) {
        await progress.close();
        if (options.reviewed) return started;
        return;
      }
      targets = started.segments;
      progress.setSummary({ ...uploadStats, files: started.queued_files });
    }
    jobId = started.job_id;
    if (options.reviewed && !jobId) {
      await progress.close();
      return started;
    }
    rememberDashcamUploadJob(jobId);
    options.onCancelAvailable?.(async () => {
      if (cancelRequested) return;
      cancelRequested = true;
      const snapshot = await cancelDashcamUploadJob(jobId);
      progress.update(snapshot, targets.length);
    });
    if (roadViewer && Array.isArray(started?.skipped) && started.skipped.length && !onlyUnuploaded && options.confirm === false) {
      showAppToast(roadViewerSkippedText(started.skipped), { duration: 4200 });
    }
    if (cancelRequested) {
      await cancelDashcamUploadJob(jobId);
      throw makeDashcamUploadCanceledError();
    }
    const result = await pollDashcamUploadJob(jobId, progress, targets.length);
    clearRememberedDashcamUploadJob(jobId);
    const resultStats = dashcamUploadStats(result.results || []);
    progress.update({
      phase: result.ok ? "complete" : "failed",
      status: result.ok ? "done" : "failed",
      step_current: Number(result.uploaded || 0),
      step_total: Number(result.total || targets.length),
      progress: result.ok ? 100 : null,
      bytes_current: result.target === "road_viewer" ? result.bytes_received : resultStats.bytes,
      bytes_total: resultStats.bytes,
    }, targets.length);
    progress.setSummary(resultStats);
    await progress.settle();
    const message = getUIText("upload_complete_count", "Upload complete {uploaded}/{total}", {
      uploaded: result.uploaded || 0,
      total: result.total || targets.length,
    });
    if (options.showSuccessToast !== false) {
      showAppToast(message, {
        tone: result.ok ? "default" : "error",
        duration: Number(options.toastDuration) || 3600,
      });
    }
    await progress.close();
    if (activityId && typeof endAppActivity === "function") {
      endAppActivity(activityId);
      activityId = null;
    }
    if (options.showResult !== false) await showDashcamUploadResult(result);
    return result;
  } catch (e) {
    progress.close();
    // A lost connection does not end the device-side job; keep its id so the
    // Logs page can pick it up again.
    if (jobId && shouldForgetDashcamUploadJob(e)) {
      clearRememberedDashcamUploadJob(jobId);
    }
    const runningJobId = e?.payload?.job_id || e?.payload?.job?.id || null;
    if (runningJobId) {
      rememberDashcamUploadJob(runningJobId);
      showAppToast(getUIText("upload_already_running", "Upload already running"), { tone: "error", duration: 3200 });
      resumeDashcamUploadJobIfNeeded({ force: true }).catch(() => {});
    } else if (isDashcamUploadCanceledError(e)) {
      showAppToast(getUIText("upload_canceled", "Upload canceled"), { duration: 2600 });
    } else if (options.showErrorToast !== false) {
      showAppToast(`${getUIText("log_upload", "Upload Logs")} ${getUIText("error", "Error")}: ${roadViewer ? roadViewerError(e) : e.message || e}`, {
        tone: "error",
        duration: Number(options.toastDuration) || 4200,
      });
    }
    if (options.reviewed) return {
      ok: false, error: e?.payload?.error || null, canceled: isDashcamUploadCanceledError(e),
    };
  } finally {
    if (activityId && typeof endAppActivity === "function") endAppActivity(activityId);
    if (jobId && dashcamUploadActiveJobId === jobId) dashcamUploadActiveJobId = null;
    options.onCancelAvailable?.(null);
    if (roadViewer && isLogsPageActive()) loadDashcamRoutes({ silent: true }).catch(() => {});
  }
}

async function uploadRecentDashcamSegments(limit, destination = "web") {
  const count = Number(limit);
  if (![2, 5, 10].includes(count)) return;
  try {
    const payload = await getJson(`/api/dashcam/recent?limit=${count}`);
    const segments = Array.isArray(payload?.segments) ? payload.segments : [];
    if (!segments.length) {
      showAppToast(getUIText("no_completed_logs", "No completed logs available."), { tone: "error" });
      return;
    }
    if (destination === "road_viewer") await startRoadViewerTransfer(segments, { onlyUnuploaded: false });
    else await uploadDashcamSegments(segments, { destination });
  } catch (error) {
    showAppToast(`${getUIText("recent_log_upload", "Upload recent logs")}: ${error.message || error}`, {
      tone: "error",
      duration: 4200,
    });
  }
}

async function showDashcamSegmentMenu(route, segment, options = {}) {
  const entry = (dashcamState.routes || []).find((item) => item.route === route);
  const timeLabel = formatDashcamSegmentTimeLabel(entry, segment);
  const fullTime = formatDashcamSegmentFullTime(entry, segment);
  const message = fullTime ? `${segment}\n${fullTime}` : segment;
  const selected = await openAppDialog({
    mode: "choice",
    title: timeLabel,
    message,
    choiceLayout: "list",
    choices: [
      { label: getUIText("play", "Play"), value: "play" },
      { label: getUIText("drive_replay", "Replay"), value: "drive_replay" },
      { label: getUIText("rv_existing_upload", "Carrot log upload"), value: "upload" },
      { label: getUIText("rv_send", "Send to Road Viewer"), value: "upload_road_viewer" },
      { label: `qcamera ${getUIText("download", "Download")}`, value: "download_qcamera" },
      { label: `rlog ${getUIText("download", "Download")}`, value: "download_rlog" },
      { label: `qlog ${getUIText("download", "Download")}`, value: "download_qlog" },
    ],
  });
  if (selected === "drive_replay") {
    options.activePlayerClose?.();
    await openDashcamDriveReplay(route, segment);
  } else if (selected === "play" && typeof options.activePlayerClose !== "function") openDashcamPlayer(route, segment);
  else if (selected === "upload") await uploadDashcamSegments([segment]);
  else if (selected === "upload_road_viewer") {
    options.activePlayerClose?.();
    await startRoadViewerTransfer([segment], { onlyUnuploaded: false, title: getUIText("rv_send_selection", "Send selection") });
  }
  else if (selected?.startsWith?.("download_")) {
    const kind = selected.replace("download_", "");
    window.open(dashcamApiPath(`download/${encodeURIComponent(segment)}`, kind), "_blank", "noopener");
  }
}

// Parse a range expression like "1, 1-2, 1,2,3,4" into a Set of segment indices.
// Supports single numbers and "a-b" / "a~b" ranges (a>b is auto-swapped).
function parseDashcamRangeInput(input) {
  const out = new Set();
  String(input || "").split(",").forEach((token) => {
    const t = token.trim();
    if (!t) return;
    const single = t.match(/^(\d+)$/);
    if (single) {
      out.add(Number.parseInt(single[1], 10));
      return;
    }
    const range = t.match(/^(\d+)\s*[-~]\s*(\d+)$/);
    if (!range) return;
    let a = Number.parseInt(range[1], 10);
    let b = Number.parseInt(range[2], 10);
    if (a > b) [a, b] = [b, a];
    if (b - a > 100000) b = a + 100000; // guard against runaway ranges
    for (let i = a; i <= b; i += 1) out.add(i);
  });
  return out;
}

// Pull every segment folder name for a route (paged), so range selection works
// even for not-yet-loaded segments and skips gaps (missing indices).
async function fetchAllDashcamSegmentNames(route, unsentOnly = false) {
  const all = [];
  const seen = new Set();
  const segmentTimes = {};
  let roadViewerStatus;
  let offset = 0;
  while (true) {
    const json = await getJson(`/api/dashcam/segments/${encodeURIComponent(route)}?offset=${offset}&limit=${DASHCAM_SEGMENT_NAME_LIMIT_MAX}&sort=${dashcamSortDirection()}`);
    const segs = Array.isArray(json.segments) ? json.segments : [];
    Object.assign(segmentTimes, json.segmentTimes || {});
    roadViewerStatus = json.road_viewer;
    for (const segment of segs) {
      if (segment && !seen.has(segment) && (!unsentOnly || json.road_viewer?.segments?.[segment] !== "uploaded")) {
        seen.add(segment);
        all.push(segment);
      }
    }
    if (!json.hasMore) break;
    const nextOffset = json.nextOffset == null ? offset + segs.length : Number(json.nextOffset);
    if (!segs.length || !Number.isFinite(nextOffset) || nextOffset <= offset) throw new Error("unavailable");
    offset = nextOffset;
  }
  const entry = (dashcamState.routes || []).find((item) => item.route === route);
  if (entry) {
    entry.segmentTimes = { ...(entry.segmentTimes || {}), ...segmentTimes };
    entry.road_viewer = roadViewerStatus;
  }
  return all;
}

async function showDashcamRangeSelect(route) {
  const entry = (dashcamState.routes || []).find((item) => item.route === route);
  if (!entry) return;

  // Load the full name list up front so we can show the available index range
  // in the dialog title and select segments that aren't lazily loaded yet.
  let names;
  try {
    names = await fetchAllDashcamSegmentNames(route);
  } catch {
    names = dashcamSegmentsForRoute(entry);
  }
  if (!names.length) names = dashcamSegmentsForRoute(entry);

  const presentIndices = names.map((name) => dashcamSegmentIndex(name));
  const minIndex = presentIndices.length ? Math.min(...presentIndices) : 0;
  const maxIndex = presentIndices.length ? Math.max(...presentIndices) : 0;
  const rangeLabel = presentIndices.length
    ? (minIndex === maxIndex ? `${minIndex}` : `${minIndex}–${maxIndex}`)
    : "";
  const title = rangeLabel
    ? `${getUIText("select_range", "Select range")} (${rangeLabel})`
    : getUIText("select_range", "Select range");

  const input = await appPrompt("", {
    title,
    placeholder: getUIText("range_input_hint", "1, 1-2, 1,2,3,4"),
  });
  if (input == null) return; // canceled
  const indices = parseDashcamRangeInput(input);
  if (!indices.size) {
    showAppToast(getUIText("range_invalid", "Enter a valid range"), { tone: "error" });
    return;
  }

  const current = (dashcamState.routes || []).find((item) => item.route === route);
  if (!current) return;

  const byIndex = new Map();
  names.forEach((name) => byIndex.set(dashcamSegmentIndex(name), name));
  let added = 0;
  indices.forEach((index) => {
    const name = byIndex.get(index);
    if (name && !dashcamState.selected.has(name)) {
      dashcamState.selected.add(name);
      added += 1;
    }
  });

  // Merge the full name list into the route so the selection count and tile
  // checkboxes reflect segments that weren't lazily loaded yet.
  if (names.length > dashcamSegmentsForRoute(current).length) {
    current.segmentFolders = mergeDashcamSegments(dashcamSegmentsForRoute(current), names);
    current.segmentCount = Math.max(dashcamSegmentCountForRoute(current), current.segmentFolders.length);
    current.segmentsHasMore = current.segmentFolders.length < current.segmentCount;
    current.segmentsNextOffset = current.segmentsHasMore ? current.segmentFolders.length : null;
    dashcamState.signature = dashcamRoutesSignature(dashcamState.routes);
  }

  if (!renderDashcamRoute(route)) renderDashcamRoutes({ animate: false });
  const total = dashcamSelectedForRoute(current).length;
  showAppToast(getUIText("range_selected", "{count} selected", { count: total }), {
    tone: added ? "default" : "error",
  });
}

async function setDashcamSort(next) {
  const dir = next === "desc" ? "desc" : "asc";
  // No menu state to refresh: the logs menu reads the direction when it opens.
  if (dashcamState.sort === dir) return;
  dashcamState.sort = dir;
  try {
    localStorage.setItem(DASHCAM_SORT_STORAGE_KEY, dir);
  } catch {}

  // Reorder sub-segments in place — no route-list reload (no full-page refresh).
  // Fully-loaded visible groups flip instantly (no network). Partially-loaded
  // visible groups keep their order until a single background fetch completes.
  // Off-screen / empty groups drop their page and lazy-load fresh in the new
  // order when shown (offset paging is order-relative).
  const routes = dashcamState.routes || [];
  const needFull = [];
  routes.forEach((entry) => {
    const rendered = dashcamState.selectedRoute === entry.route;
    const loaded = dashcamSegmentsForRoute(entry).length;
    if (rendered && loaded > 0) {
      if (dashcamRouteHasMoreSegments(entry)) {
        needFull.push(entry);
      } else {
        entry.segmentFolders = mergeDashcamSegments(dashcamSegmentsForRoute(entry), [], dir);
      }
    } else {
      const total = dashcamSegmentCountForRoute(entry);
      entry.segmentFolders = [];
      entry.segmentsNextOffset = 0;
      entry.segmentsHasMore = total > 0;
    }
  });

  const host = document.getElementById("dashcamRoutes");
  dashcamState.signature = dashcamRoutesSignature(routes);
  if (host) host.dataset.signature = "";
  if (isLogsPageActive()) renderDashcamRoutes({ animate: false });
  requestAnimationFrame(() => maybeLoadVisibleDashcamSegments());

  if (!needFull.length) return;
  await Promise.all(needFull.map(async (entry) => {
    let names = [];
    try {
      names = await fetchAllDashcamSegmentNames(entry.route);
    } catch {
      names = [];
    }
    if (dashcamSortDirection() !== dir) return; // sort changed again mid-flight
    if (names.length) {
      entry.segmentFolders = mergeDashcamSegments(names, [], dir);
      entry.segmentCount = Math.max(dashcamSegmentCountForRoute(entry), entry.segmentFolders.length);
      entry.segmentsHasMore = entry.segmentFolders.length < entry.segmentCount;
      entry.segmentsNextOffset = entry.segmentsHasMore ? entry.segmentFolders.length : null;
    } else {
      entry.segmentFolders = mergeDashcamSegments(dashcamSegmentsForRoute(entry), [], dir);
    }
  }));
  if (dashcamSortDirection() !== dir) return;
  dashcamState.signature = dashcamRoutesSignature(routes);
  if (host) host.dataset.signature = "";
  if (isLogsPageActive()) renderDashcamRoutes({ animate: false });
}

// "Select all" for a group: pull the full segment list (covers not-yet-loaded
// segments) then select every one. Clearing only needs the loaded set.
async function toggleDashcamRouteSelectAll(route, shouldClear) {
  const entry = (dashcamState.routes || []).find((item) => item.route === route);
  if (!entry) return;

  if (shouldClear) {
    for (const item of dashcamSegmentsForRoute(entry)) dashcamState.selected.delete(item);
    if (!updateDashcamRouteSelectionUi(route)) renderDashcamRoutes({ animate: false });
    return;
  }

  let names;
  try {
    names = await fetchAllDashcamSegmentNames(route);
  } catch {
    names = dashcamSegmentsForRoute(entry);
  }
  const current = (dashcamState.routes || []).find((item) => item.route === route);
  if (!current) return;
  if (!names.length) names = dashcamSegmentsForRoute(current);

  if (names.length > dashcamSegmentsForRoute(current).length) {
    current.segmentFolders = mergeDashcamSegments(dashcamSegmentsForRoute(current), names);
    current.segmentCount = Math.max(dashcamSegmentCountForRoute(current), current.segmentFolders.length);
    current.segmentsHasMore = current.segmentFolders.length < current.segmentCount;
    current.segmentsNextOffset = current.segmentsHasMore ? current.segmentFolders.length : null;
    dashcamState.signature = dashcamRoutesSignature(dashcamState.routes);
  }

  for (const item of dashcamSegmentsForRoute(current)) dashcamState.selected.add(item);
  if (!renderDashcamRoute(route)) renderDashcamRoutes({ animate: false });
}

function uploadDashcamRoute(route, onlyUnuploaded = true) {
  const entry = dashcamState.routes.find(item => item.route === route);
  const scope = formatDashcamTimeRange(entry?.routeStartEpoch, entry?.routeEndEpoch) || dashcamRouteTitle(route);
  return startRoadViewerTransfer(() => fetchAllDashcamSegmentNames(route, onlyUnuploaded), { onlyUnuploaded, scope });
}

function dashcamDeleteConfirmHtml(entry) {
  const route = String(entry?.route || "");
  const routeTimeRange = formatDashcamTimeRange(entry?.routeStartEpoch, entry?.routeEndEpoch);
  const timeLabel = routeTimeRange || entry?.dateLabel || dashcamRouteTitle(route) || "—";
  const segmentCount = dashcamSegmentCountForRoute(entry);
  const sizeBytes = Number(entry?.sizeBytes) || 0;
  const sizeLabel = sizeBytes > 0 ? formatLogBytes(sizeBytes) : getUIText("upload_size_unknown", "size unknown");
  const preservedNotice = entry?.preserved
    ? `<div class="app-dialog__deleteNotice">${escapeHtml(getUIText("dashcam_delete_preserved_notice", "This drive is marked as preserved from automatic deletion."))}</div>`
    : "";
  return `<div class="app-dialog__deleteBrief">
    <div class="app-dialog__deleteCard">
      <div class="app-dialog__deleteRow">
        <span>${escapeHtml(getUIText("dashcam_delete_confirm_time", "Drive time"))}</span>
        <strong>${escapeHtml(timeLabel)}</strong>
      </div>
      <div class="app-dialog__deleteRow">
        <span>${escapeHtml(getUIText("dashcam_delete_confirm_segments", "Segments"))}</span>
        <strong>${escapeHtml(getUIText("segment_count", "{count} segments", { count: segmentCount }))}</strong>
      </div>
      <div class="app-dialog__deleteRow">
        <span>${escapeHtml(getUIText("dashcam_delete_confirm_size", "Estimated space freed"))}</span>
        <strong>${escapeHtml(sizeLabel)}</strong>
      </div>
      <div class="app-dialog__deleteId">${escapeHtml(route)}</div>
    </div>
    ${preservedNotice}
    <p class="app-dialog__deleteWarn">${escapeHtml(getUIText("dashcam_delete_irreversible", "Deleted drive logs and videos cannot be recovered."))}</p>
  </div>`;
}

function dashcamDeleteErrorMessage(error) {
  const code = String(error?.errorCode || error?.payload?.error_code || "").toUpperCase();
  if (code === "ONROAD_BLOCKED") {
    return getUIText("dashcam_delete_blocked_onroad", "Cannot delete drive logs while driving.");
  }
  if (code === "ACTIVE_ROUTE_BLOCKED") {
    return getUIText("dashcam_delete_blocked_active", "Cannot delete a currently recording drive.");
  }
  if (code === "DRIVE_STATE_UNAVAILABLE") {
    return getUIText("dashcam_delete_blocked_unavailable", "Cannot verify driving state; deletion is blocked.");
  }
  const detail = error?.message || String(error || "");
  const prefix = getUIText("dashcam_delete_failed", "Failed to delete drive");
  return detail ? `${prefix}: ${detail}` : prefix;
}

async function deleteDashcamRoute(route) {
  if (!route || dashcamState.deletingRoutes?.has(route)) return false;
  const entry = (dashcamState.routes || []).find((item) => item.route === route);
  if (!entry) return false;
  const isOnroad = Boolean(dashcamState.isOnroad || entry.deleteBlockReason === "onroad");
  const isUnavailable = Boolean(dashcamState.driveStateUnavailable || entry.deleteBlockReason === "state_unavailable");
  const isActive = Boolean(entry.isActive || entry.deleteBlockReason === "active_route");
  if (entry.deletable === false || isOnroad || isUnavailable || isActive) {
    showAppToast(
      isActive
        ? getUIText("dashcam_delete_blocked_active", "Cannot delete a currently recording drive.")
        : isUnavailable
          ? getUIText("dashcam_delete_blocked_unavailable", "Cannot verify driving state; deletion is blocked.")
          : getUIText("dashcam_delete_blocked_onroad", "Cannot delete drive logs while driving."),
      { tone: "error", duration: 3600 },
    );
    return false;
  }

  const confirmed = await appConfirm("", {
    title: getUIText("dashcam_delete_route", "Delete drive"),
    html: true,
    messageHtml: dashcamDeleteConfirmHtml(entry),
    confirmLabel: getUIText("delete", "Delete"),
    cancelLabel: getUIText("cancel", "Cancel"),
    confirmDanger: true,
  });
  if (!confirmed) return false;

  dashcamState.deletingRoutes.add(route);
  if (!renderDashcamRoute(route)) renderDashcamRoutes({ animate: false });
  try {
    const result = await requestJson(`/api/dashcam/routes/${encodeURIComponent(route)}`, {
      method: "DELETE",
      cache: "no-store",
    });
    const removedSegments = new Set(dashcamSegmentsForRoute(entry));
    for (const seg of removedSegments) dashcamState.selected.delete(seg);
    dashcamState.expanded.delete(route);
    if (dashcamState.routeHeights) delete dashcamState.routeHeights[route];
    if (dashcamState.segmentScrollTops) delete dashcamState.segmentScrollTops[route];
    dashcamState.routes = (dashcamState.routes || []).filter((item) => item.route !== route);
    dashcamState.total = Math.max(0, (Number(dashcamState.total) || 0) - 1);
    if (result?.storage && typeof result.storage === "object") {
      dashcamState.storage = result.storage;
    }
    if (dashcamState.searchRoute?.route === route) dashcamState.searchRoute = null;
    if (dashcamState.selectedRoute === route) {
      openDashcamDetail(null, { push: false });
      history.replaceState({ page: "logs" }, "");
    }
    dashcamState.signature = dashcamRoutesSignature(dashcamState.routes);
    const host = document.getElementById("dashcamRoutes");
    if (host) host.dataset.signature = "";
    renderDashcamStorage();
    renderDashcamRoutes({ animate: false });
    const rawCount = result?.deletedSegments ?? dashcamSegmentCountForRoute(entry);
    const count = Number.isFinite(Number(rawCount)) ? Number(rawCount) : dashcamSegmentCountForRoute(entry);
    const rawFreed = result?.freedBytes ?? entry.sizeBytes ?? 0;
    const freed = formatLogBytes(Number.isFinite(Number(rawFreed)) ? Number(rawFreed) : 0);
    showAppToast(
      getUIText("dashcam_delete_success", "Drive deleted · {count} segments ({size} freed)", {
        count,
        size: freed,
      }),
      { tone: "success", duration: 3600 },
    );
    window.dispatchEvent(new Event("carrot:dashcamchange"));
    loadDashcamRoutes({ silent: true }).catch(() => {});
    return true;
  } catch (error) {
    showAppToast(dashcamDeleteErrorMessage(error), { tone: "error", duration: 4200 });
    // Always re-sync route list and storage after any error (including 500 or network loss)
    // so partially deleted segments or changed driving state are reflected immediately.
    loadDashcamRoutes({ silent: true }).catch(() => {});
    window.dispatchEvent(new Event("carrot:dashcamchange"));
    return false;
  } finally {
    dashcamState.deletingRoutes.delete(route);
    if ((dashcamState.routes || []).some((item) => item.route === route)) {
      if (!renderDashcamRoute(route)) renderDashcamRoutes({ animate: false });
    }
  }
}

async function showDashcamRouteMenu(route) {
  if (!route) return;
  const entry = (dashcamState.routes || []).find((item) => item.route === route);
  const canDelete = Boolean(
    entry
    && entry.deletable !== false
    && !dashcamState.isOnroad
    && !dashcamState.driveStateUnavailable
    && !entry.isActive
    && !dashcamState.deletingRoutes?.has(route),
  );
  const choices = [
    { label: getUIText("route_summary", "주행요약"), value: "summary" },
    { label: `${getUIText("select_range", "Select range")}…`, value: "range" },
  ];
  const targets = entry ? dashcamSelectedForRoute(entry) : [];
  if (targets.length) choices.push(
    { label: getUIText("rv_send_unuploaded", "Send unsent to Road Viewer"), value: "road-viewer-new" },
    { label: getUIText("rv_resend", "Send all selected to Road Viewer"), value: "road-viewer" },
    { label: getUIText("upload_selected", "Upload selected"), value: "upload" },
  );
  if (canDelete) {
    choices.push({ label: getUIText("dashcam_delete_route", "Delete drive"), value: "delete", danger: true });
  }
  const selected = await openAppDialog({
    mode: "choice",
    title: getUIText("group_menu", "Group menu"),
    message: dashcamRouteTitle(route),
    choiceLayout: "list",
    choices,
  });
  if (selected === "summary") await openRouteSummary(route);
  else if (selected === "range") await showDashcamRangeSelect(route);
  else if (selected === "delete") await deleteDashcamRoute(route);
  else if (selected === "upload") await uploadDashcamSegments(targets);
  else if (selected === "road-viewer" || selected === "road-viewer-new") {
    await startRoadViewerTransfer(targets, { onlyUnuploaded: selected === "road-viewer-new", title: getUIText("rv_send_selection", "Send selection") });
  }
}

export {
  cancelDashcamRouteRender,
  dashcamDefaultRouteHeight,
  dashcamDeleteConfirmHtml,
  dashcamLayoutKey,
  deleteDashcamRoute,
  loadDashcamReadState,
  dashcamSelectedForRoute,
  dashcamSortDirection,
  dashcamState,
  dashcamWindowNeedsRender,
  loadDashcamRoutes,
  markDashcamScrollBusy,
  maybeLoadMoreDashcamRoutes,
  openDashcamPlayer,
  renderDashcamRoutes,
  renderDashcamStorage,
  resumeDashcamUploadJobIfNeeded,
  scheduleDashcamWindowRender,
  scheduleSegmentListScrollPersist,
  setDashcamLoadingMoreUi,
  setDashcamSort,
  showDashcamRouteMenu,
  showDashcamSegmentMenu,
  startDashcamAutoRefresh,
  toggleDashcamRouteSelectAll,
  updateDashcamRouteSelectionUi,
  uploadDashcamSegments,
  uploadRecentDashcamSegments,
};

export { loadRoadViewerRouteSummary, roadViewerRouteProgress, uploadDashcamRoute, openDashcamDetail, startRoadViewerTransfer };
