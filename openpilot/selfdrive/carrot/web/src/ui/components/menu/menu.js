const DEFAULT_ITEM_SELECTOR = '[role^="menuitem"]';
const mountedMenus = new WeakMap();

function requireEventTarget(value, name) {
  if (!value || typeof value.addEventListener !== "function" || typeof value.removeEventListener !== "function") {
    throw new TypeError(`${name} must be an event target`);
  }
  return value;
}

function itemIsDisabled(item) {
  return Boolean(
    item?.disabled
    || item?.hidden
    || item?.getAttribute?.("disabled") != null
    || item?.getAttribute?.("aria-disabled") === "true"
    || item?.getAttribute?.("aria-hidden") === "true"
    || item?.classList?.contains?.("is-disabled"),
  );
}

function closestItem(target, selector, panel) {
  let item = typeof target?.closest === "function" ? target.closest(selector) : null;
  if (!item) {
    for (let current = target; current && current !== panel; current = current.parentElement || current.parentNode) {
      if (typeof current.matches === "function" && current.matches(selector)) {
        item = current;
        break;
      }
    }
  }
  return item && panel.contains(item) ? item : null;
}

/**
 * Mount an accessible menu-button controller.
 *
 * The optional environment keeps browser globals out of the behavior module and
 * makes the controller usable in focused DOM tests.
 */
export function createMenuController(options = {}, injectedEnvironment = {}) {
  const {
    root,
    trigger,
    panel,
    itemSelector = DEFAULT_ITEM_SELECTOR,
    beforeOpen,
    onSelect,
  } = options;
  const environment = options.environment || injectedEnvironment;
  const documentRoot = options.documentRoot || environment.document || root?.ownerDocument || globalThis.document;

  requireEventTarget(root, "root");
  requireEventTarget(trigger, "trigger");
  requireEventTarget(panel, "panel");
  requireEventTarget(documentRoot, "documentRoot");
  if (typeof root.contains !== "function" || typeof panel.contains !== "function") {
    throw new TypeError("root and panel must support contains()");
  }
  if (typeof panel.querySelectorAll !== "function") {
    throw new TypeError("panel must support querySelectorAll()");
  }
  if (typeof itemSelector !== "string" || !itemSelector.trim()) {
    throw new TypeError("itemSelector must be a non-empty string");
  }

  const previous = mountedMenus.get(root);
  if (previous) previous.destroy();

  let openState = trigger.getAttribute?.("aria-expanded") === "true"
    || (!panel.hidden && root.classList?.contains?.("is-open"));
  let destroyed = false;
  let controller;

  function sync() {
    if (destroyed) return false;
    root.classList?.toggle?.("is-open", openState);
    panel.hidden = !openState;
    trigger.setAttribute?.("aria-expanded", openState ? "true" : "false");
    panel.setAttribute?.("aria-hidden", openState ? "false" : "true");
    return openState;
  }

  function open() {
    if (destroyed) return false;
    if (!openState) {
      if (typeof beforeOpen === "function" && beforeOpen(controller) === false) return false;
      openState = true;
      sync();
    } else {
      sync();
    }

    return true;
  }

  function close() {
    if (destroyed) return false;
    const wasOpen = openState;
    openState = false;
    sync();
    return wasOpen;
  }

  function toggle() {
    if (destroyed) return false;
    if (openState) {
      close();
      return false;
    }
    open();
    return openState;
  }

  function onTriggerClick() {
    toggle();
  }

  function onPanelClick(event) {
    if (!openState) return;
    const item = closestItem(event.target, itemSelector, panel);
    if (!item || itemIsDisabled(item)) return;
    close();
    if (typeof onSelect === "function") onSelect(item, event, controller);
  }

  function onDocumentPointerdown(event) {
    if (!openState) return;
    const target = event.target;
    if (root.contains(target) || trigger.contains?.(target) || panel.contains(target)) return;
    close();
  }

  function destroy() {
    if (destroyed) return;
    if (openState) {
      openState = false;
      sync();
    }
    trigger.removeEventListener("click", onTriggerClick);
    panel.removeEventListener("click", onPanelClick);
    documentRoot.removeEventListener("pointerdown", onDocumentPointerdown);
    destroyed = true;
    if (mountedMenus.get(root) === controller) mountedMenus.delete(root);
  }

  controller = Object.freeze({
    open,
    close,
    toggle,
    sync,
    destroy,
    get isOpen() {
      return !destroyed && openState;
    },
    get destroyed() {
      return destroyed;
    },
  });

  trigger.setAttribute?.("aria-haspopup", "menu");
  if (panel.id) trigger.setAttribute?.("aria-controls", panel.id);
  if (!panel.getAttribute?.("role")) panel.setAttribute?.("role", "menu");
  sync();

  trigger.addEventListener("click", onTriggerClick);
  panel.addEventListener("click", onPanelClick);
  documentRoot.addEventListener("pointerdown", onDocumentPointerdown);
  mountedMenus.set(root, controller);

  return controller;
}
