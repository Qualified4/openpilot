"use strict";

/* Tab motion: a short directional enter for the page or panel that a tab
   reveals, and a sliding indicator for the tab bar. Only transform and
   opacity move, so a switch never reflows the page or shifts its scroll. */
(function installTabMotion(root) {
  const DURATION_MS = 160;
  const OFFSET_PX = 14;
  const EASING = "cubic-bezier(0.22, 1, 0.36, 1)";
  const ENTER_CLASSES = ["tab-enter", "tab-enter--forward", "tab-enter--backward"];
  const running = new WeakMap();

  function prefersReducedMotion() {
    return Boolean(root.matchMedia?.("(prefers-reduced-motion: reduce)")?.matches);
  }

  // Tabs further right enter from the right, tabs further left from the left.
  function direction(order, from, to) {
    const fromIndex = order.indexOf(from);
    const toIndex = order.indexOf(to);
    if (fromIndex < 0 || toIndex < 0 || fromIndex === toIndex) return null;
    return toIndex > fromIndex ? "forward" : "backward";
  }

  function cancel(element) {
    if (!element) return;
    const state = running.get(element);
    if (state) {
      root.clearTimeout(state.timer);
      element.removeEventListener("animationend", state.finish);
      running.delete(element);
    }
    element.classList.remove(...ENTER_CLASSES);
  }

  // Restarts cleanly when called again mid-animation, so quick repeated taps
  // never stack animations or leave a half-faded page behind.
  function enter(element, way) {
    if (!element) return false;
    cancel(element);
    if ((way !== "forward" && way !== "backward") || prefersReducedMotion()) return false;
    void element.offsetWidth;
    element.classList.add("tab-enter", `tab-enter--${way}`);
    const finish = (event) => {
      if (event && event.target !== element) return;
      cancel(element);
    };
    element.addEventListener("animationend", finish);
    running.set(element, { finish, timer: root.setTimeout(finish, DURATION_MS + 90) });
    return true;
  }

  // Moves the bar's indicator under the active tab. The first placement and
  // any placement without an active tab happen without a slide.
  function syncIndicator(bar, activeSelector = ".active", immediate = false) {
    const indicator = bar?.querySelector?.(".tab-indicator");
    if (!indicator) return false;
    const active = bar.querySelector(activeSelector);
    const rect = active?.getBoundingClientRect();
    if (!rect?.width) {
      indicator.hidden = true;
      bar.classList.remove("has-tab-indicator");
      return false;
    }
    const first = indicator.hidden || !bar.classList.contains("has-tab-indicator");
    const origin = bar.getBoundingClientRect();
    const left = rect.left - origin.left - bar.clientLeft + bar.scrollLeft;
    const top = rect.top - origin.top - bar.clientTop + bar.scrollTop;
    const previousTransform = indicator.style.transform;
    indicator.hidden = false;
    indicator.style.width = `${rect.width}px`;
    indicator.style.height = `${rect.height}px`;
    indicator.style.transform = `translate3d(${left}px, ${top}px, 0)`;
    bar.classList.add("has-tab-indicator");
    if (first || (immediate && previousTransform !== indicator.style.transform)) {
      indicator.style.transition = "none";
      void indicator.offsetWidth;
      indicator.style.transition = "";
    }
    return true;
  }

  // The pill stays put while content scrolls. It steps aside only for an open
  // dialog or the on-screen keyboard, which need the space it covers.
  function installFloatingTabs(doc) {
    const bar = doc?.querySelector?.("nav.topbar");
    if (!bar || bar.dataset.motionBound) return;
    bar.dataset.motionBound = "1";
    const mobile = root.matchMedia("(width < 850px)");
    const html = doc.documentElement;
    const owners = {
      home: "#pageHome",
      setting: "#settingScreenGroups, #settingScreenItems",
      logs: "#dashcamRoutes, #screenrecordVideos, .hybrid-record-detail",
      tools: "#pageTools > .tools-scroll-stack",
    };
    const dialogs = '[aria-modal="true"], #appDialog, #toolsNotificationsBackdrop';
    let enabled, modal, wasInert;

    function sync() {
      enabled = Boolean(mobile.matches && owners[html.dataset.page]);
      const blocked = enabled && [...doc.querySelectorAll(dialogs)].some(el => el.getClientRects().length);
      if (blocked && !modal) {
        wasInert = bar.inert;
        bar.inert = true;
      } else if (!blocked && modal) bar.inert = wasInert;
      modal = blocked;
      const typing = html.dataset.kbOpen === "1" && !bar.matches(":has(:focus-visible)");
      bar.classList.toggle("is-tucked", enabled && (modal || typing));
    }

    bar.addEventListener("focusin", sync);
    doc.addEventListener("focusin", ({ target }) => {
      if (!enabled || modal || html.dataset.kbOpen === "1" || bar.contains(target) || !target.matches(":focus-visible")) return;
      if (target.closest(owners[html.dataset.page]) && target.getBoundingClientRect().bottom > bar.offsetTop) {
        target.scrollIntoView({ block: "nearest", inline: "nearest", behavior: "instant" });
      }
    });
    root.addEventListener("carrot:pagechange", () => {
      sync();
      root.CarrotViewport?.updateMetrics?.();
    });
    mobile.addEventListener("change", sync);

    const observer = new MutationObserver(sync);
    observer.observe(html, { attributeFilter: ["data-kb-open", "data-page"] });
    observer.observe(doc.body, { childList: true });
    for (const el of doc.querySelectorAll(".app-dialog, #hybridSearchPanel, #modelLibraryDialog, #toolsNotificationsBackdrop")) {
      observer.observe(el, { attributeFilter: ["hidden"] });
    }
    // Setting details mount their own history dialog.
    for (const panel of doc.querySelectorAll("#settingScreenItems")) {
      observer.observe(panel, { subtree: true, childList: true, attributeFilter: ["hidden"] });
    }
    sync();
  }

  installFloatingTabs(root.document);

  root.CarrotTabMotion = Object.freeze({
    DURATION_MS, OFFSET_PX, EASING, direction, enter, cancel, syncIndicator, prefersReducedMotion,
  });
})(globalThis);
