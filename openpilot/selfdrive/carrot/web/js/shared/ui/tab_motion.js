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

  function scrollState(previous, position, max) {
    const y = Math.max(0, Math.min(position, max));
    if (max <= 52 || y <= 16 || max - y <= 24) return { hidden: false, anchor: y };
    const hidden = previous?.hidden ?? false;
    const anchor = hidden ? Math.max(previous.anchor, y) : Math.min(previous?.anchor ?? 0, y);
    if (hidden ? anchor - y >= 6 : y >= 28 && y - anchor >= 12) return { hidden: !hidden, anchor: y };
    return { hidden, anchor };
  }

  function installFloatingTabs(doc) {
    const bar = doc?.querySelector?.("nav.topbar");
    if (!bar || bar.dataset.motionBound) return;
    bar.dataset.motionBound = "1";
    const mobile = root.matchMedia("(width < 850px)");
    const html = doc.documentElement;
    const owners = {
      home: "#pageHome",
      setting: "#settingScreenGroups, #settingScreenItems",
      logs: "#dashcamRoutes, #screenrecordVideos, .hybrid-record-detail, .hybrid-record-detail .dashcam-segment-list",
      tools: "#pageTools > .tools-scroll-stack",
    };
    const panels = "#settingScreenGroups, #settingScreenItems, #logsDashcamPanel, #logsScreenPanel, .hybrid-records, #pageTools";
    const dialogs = '[aria-modal="true"], #appDialog, #toolsNotificationsBackdrop';
    const positions = new Map();
    let current, state, frame, timer, enabled, modal, keyboard, tabFocus, armed;
    let width = root.innerWidth;
    let wasInert;

    function paint(hidden, immediate = false) {
      if (hidden === bar.classList.contains("is-scroll-hidden") && (!immediate || !bar.getAnimations().length)) return;
      root.clearTimeout(timer);
      if (immediate) bar.classList.add("tabs-instant");
      bar.classList.toggle("is-scroll-hidden", hidden);
      bar.classList.remove("is-scroll-hidden-done");
      if (hidden) {
        const finish = () => bar.classList.add("is-scroll-hidden-done");
        if (prefersReducedMotion() || immediate) finish();
        else timer = root.setTimeout(finish, 220);
      }
      if (immediate) {
        void bar.offsetWidth;
        bar.classList.remove("tabs-instant");
      }
    }

    function measure(el) {
      const max = Math.max(0, el.scrollHeight - el.clientHeight);
      return { max, y: Math.max(0, Math.min(el.scrollTop, max)) };
    }

    const sizes = new ResizeObserver(() => remeasure(true));

    function reset() {
      sizes.disconnect();
      root.cancelAnimationFrame(frame);
      frame = 0;
      armed = false;
      current = state = null;
      positions.clear();
      const selector = owners[html.dataset.page];
      enabled = Boolean(mobile.matches && selector);
      const blocked = enabled && [...doc.querySelectorAll(dialogs)].some(el => el.getClientRects().length);
      if (blocked && !modal) {
        wasInert = bar.inert;
        bar.inert = true;
      } else if (!blocked && modal) bar.inert = wasInert;
      modal = blocked;
      keyboard = html.dataset.kbOpen === "1";
      tabFocus = enabled && bar.matches(":has(:focus-visible)");
      paint(enabled && (modal || (keyboard && !tabFocus)), true);
      if (!enabled || modal || keyboard) return;
      for (const el of doc.querySelectorAll(selector)) {
        if (!el.clientHeight) continue;
        positions.set(el, measure(el));
        sizes.observe(el);
      }
      const bodyScroll = doc.scrollingElement && measure(doc.scrollingElement);
      if (bodyScroll?.max > 0) positions.set(doc.scrollingElement, bodyScroll);
    }

    function scroll(event) {
      const el = event.target === doc ? doc.scrollingElement : event.target;
      const last = positions.get(el);
      if (!last || !el.clientHeight) return;
      const next = measure(el);
      positions.set(el, next);
      if (next.max < last.max && next.y < last.y && next.y === next.max) return reset();
      if (next.y === last.y || !armed || tabFocus) return;
      if (current !== el) {
        current = el;
        state = { hidden: state?.hidden ?? false, anchor: last.y };
      }
      state = scrollState(state, next.y, next.max);
      if (!frame) frame = root.requestAnimationFrame(() => {
        frame = 0;
        paint(state.hidden);
      });
    }

    function remeasure(resizing = false) {
      if (!enabled) return;
      for (const [el, last] of positions) {
        if (!el.isConnected || !el.clientHeight) return reset();
        const next = measure(el);
        if (next.max === last.max) continue;
        if (!resizing && el === current && next.max < last.max) return reset();
        if (el === current && (next.max <= 52 || next.y <= 16 || next.max - next.y <= 24)) return reset();
        positions.set(el, next);
        if (el === current) state.anchor = next.y;
      }
    }

    function arm(event) {
      if (!enabled || modal || keyboard) return;
      if (event.type === "keydown" && !["ArrowUp", "ArrowDown", "PageUp", "PageDown", "Home", "End", " "].includes(event.key)) return;
      if (event.type === "pointerdown" || event.type.startsWith("touch")) tabFocus = false;
      armed = true;
    }

    const capture = { passive: true, capture: true };
    for (const type of ["wheel", "touchstart", "touchmove", "pointerdown", "keydown"]) doc.addEventListener(type, arm, capture);
    doc.addEventListener("scroll", scroll, capture);
    bar.addEventListener("click", () => { if (enabled) reset(); });
    doc.addEventListener("focusin", ({ target }) => {
      if (!enabled || modal) return;
      if (bar.contains(target)) {
        reset();
        return;
      }
      tabFocus = false;
      if (keyboard || !target.matches(":focus-visible")) return;
      if ([...positions.keys()].some(el => el.contains(target)) && target.getBoundingClientRect().bottom > bar.offsetTop) {
        reset();
        target.scrollIntoView({ block: "nearest", inline: "nearest", behavior: "instant" });
      }
    });
    bar.addEventListener("focusout", () => { tabFocus = false; });
    root.addEventListener("carrot:pagechange", () => {
      reset();
      root.CarrotViewport?.updateMetrics?.();
    });
    root.addEventListener("resize", () => {
      if (width !== root.innerWidth) {
        width = root.innerWidth;
        reset();
      } else remeasure(true);
    });
    root.visualViewport?.addEventListener("resize", () => remeasure(true));
    root.addEventListener("orientationchange", reset);
    mobile.addEventListener("change", reset);

    // Watch panel state and modal visibility independently of scrolling. Only
    // list mutations need a new extent; telemetry elsewhere must not re-arm it.
    const observer = new MutationObserver(records => {
      if (!mobile.matches) return;
      let changed = false;
      for (const { target, attributeName, oldValue, addedNodes, removedNodes } of records) {
        if (target.closest(".page[hidden]")) continue;
        if (attributeName) {
          if (target.getAttribute(attributeName) === oldValue) continue;
          if (target === html || target.matches(panels) || target.matches(dialogs) || target.querySelector(dialogs)) return reset();
        } else if (target === doc.body || target.id === "dashcamDetailCard") {
          if (target.id === "dashcamDetailCard") return reset();
          for (const node of [...addedNodes, ...removedNodes]) {
            if (node.nodeType === 1 && (node.matches(dialogs) || node.querySelector(dialogs))) return reset();
          }
        }
        if (current && (target === current || current.contains(target))) changed = true;
      }
      if (changed) remeasure();
    });
    observer.observe(html, { attributeOldValue: true, attributeFilter: ["data-kb-open", "data-page"] });
    observer.observe(doc.body, { childList: true });
    for (const el of doc.querySelectorAll(".app-dialog, #hybridSearchPanel, #modelLibraryDialog, #toolsNotificationsBackdrop")) {
      observer.observe(el, { attributeOldValue: true, attributeFilter: ["hidden"] });
    }
    for (const panel of doc.querySelectorAll(panels + ", #pageHome")) {
      observer.observe(panel, {
        subtree: true, childList: true, attributeOldValue: true, attributeFilter: ["hidden"],
      });
    }
    const panelState = new MutationObserver(records => {
      if (enabled && records.some(r => !r.target.closest(".page[hidden]") &&
          r.oldValue !== r.target.getAttribute(r.attributeName))) reset();
    });
    for (const panel of doc.querySelectorAll(panels)) {
      panelState.observe(panel, { attributeOldValue: true, attributeFilter: ["class", "style"] });
    }
    reset();
  }

  installFloatingTabs(root.document);

  root.CarrotTabMotion = Object.freeze({
    scrollState,
    DURATION_MS, OFFSET_PX, EASING, direction, enter, cancel, syncIndicator, prefersReducedMotion,
  });
})(globalThis);
