// SPDX-License-Identifier: AGPL-3.0-or-later

import { apiFetch } from "./api";
import { extractItemTitle } from "./presets";
import { el, state } from "./state";
import { setPlainText, setText, setTitle } from "./i18n";
import type { TextKey } from "./i18n";
import type { ContextMenuItem, WindowStyle } from "./types";

export function closeAllDropdowns(exceptId: string | null = null): void {
  document.querySelectorAll<HTMLElement>(".fd-dropdown.open").forEach((dd) => {
    if (!exceptId || dd.id !== exceptId) {
      dd.classList.remove("open");
      const trig = dd.querySelector<HTMLElement>(".fd-pill-trigger, .action-row");
      if (trig) trig.setAttribute("aria-expanded", "false");
    }
  });
}

/** Copies the title of a menu item to its pill, with its dictionary key when it has one. */
function copyItemTitle(label: HTMLElement | null, item: HTMLElement, value: string): void {
  const key = item.querySelector<HTMLElement>("span[data-i18n]")?.dataset.i18n;
  if (key) setText(label, key as TextKey);
  else setPlainText(label, extractItemTitle(item) || value);
}

export function setDropdownValue(dropdownId: string, value: string): void {
  const dd = el<HTMLElement>(dropdownId);
  if (!dd) return;
  dd.dataset.value = value;
  let selectedItem: HTMLElement | null = null;
  dd.querySelectorAll<HTMLElement>(".fd-menu-item").forEach((item) => {
    const match = item.dataset.value === value;
    item.classList.toggle("selected", match);
    if (match) selectedItem = item;
  });

  if (!selectedItem) return;
  const chosen: HTMLElement = selectedItem;

  if (dropdownId === "preset-dropdown") {
    copyItemTitle(el("preset-label"), chosen, value);
    const srcDot = chosen.querySelector<HTMLElement>(".led-dot");
    const dstDot = dd.querySelector<HTMLElement>("#preset-trigger .led-dot");
    if (srcDot && dstDot) dstDot.className = srcDot.className;
  } else if (dropdownId === "layer-dropdown") {
    copyItemTitle(el("layer-label"), chosen, value);
    const srcDot = chosen.querySelector<HTMLElement>(".led-dot");
    const dstDot = dd.querySelector<HTMLElement>("#layer-trigger .led-dot");
    if (srcDot && dstDot) dstDot.className = srcDot.className;
  } else if (dropdownId === "sim-dropdown") {
    copyItemTitle(el("sim-label"), chosen, value);
    if (chosen.dataset.detail) {
      setText(el("sim-detail"), chosen.dataset.detail as TextKey);
    }
  }
}

/** Overrides the pill label without touching the selected menu item (a searched place name). */
export function setDropdownLabel(dropdownId: string, label: string): void {
  const labelIds: Record<string, string> = {
    "preset-dropdown": "preset-label",
    "layer-dropdown": "layer-label",
    "sim-dropdown": "sim-label",
  };
  const id = labelIds[dropdownId];
  if (!id) return;
  setPlainText(el(id), label);
}

/**
 * Selects the custom zone in the zone pill. `label` is the searched place name when there is one,
 * otherwise the generic "custom zone": the pill must never keep naming a preset the box left behind.
 */
export function setCustomZone(label?: string | null): void {
  setDropdownValue("preset-dropdown", "custom");
  if (label) setDropdownLabel("preset-dropdown", label);
  else setText(el("preset-label"), "zone.custom");
}

export function wireDropdown(dropdownId: string, onChange?: (val: string) => void): void {
  const dd = el<HTMLElement>(dropdownId);
  if (!dd) return;
  const trigger = dd.querySelector<HTMLElement>(".fd-pill-trigger, .action-row");
  if (trigger) {
    trigger.addEventListener("mousedown", (e) => e.stopPropagation());
    trigger.addEventListener("click", (e) => {
      e.stopPropagation();
      const willOpen = !dd.classList.contains("open");
      closeAllDropdowns(willOpen ? dropdownId : null);
      dd.classList.toggle("open", willOpen);
      trigger.setAttribute("aria-expanded", willOpen ? "true" : "false");
    });
  }

  dd.querySelectorAll<HTMLElement>(".fd-menu-item").forEach((item) => {
    const choose = (e: Event) => {
      e.stopPropagation();
      const target = e.currentTarget as HTMLElement | null;
      const btn = (target && target.closest<HTMLElement>(".fd-menu-item")) || item;
      const val = btn.dataset.value || "";
      setDropdownValue(dropdownId, val);
      closeAllDropdowns();
      if (onChange) onChange(val);
    };
    item.addEventListener("mousedown", (e) => {
      e.stopPropagation();
      e.preventDefault();
    });
    item.addEventListener("click", choose);
  });
}

export function sendWindowAction(action: string): void {
  apiFetch(`/api/window/${action}`, { method: "POST" }).catch(() => {});
}

export function syncMaximizeUi(maximized: boolean): void {
  state.isMaximized = Boolean(maximized);
  for (const id of ["win-maximize", "win-maximize-flow"]) {
    const btn = el(id);
    if (!btn) continue;
    btn.classList.toggle("is-maximized", state.isMaximized);
    setTitle(btn, state.isMaximized ? "win.restore" : "win.maximize");
  }
}

export function toggleMaximizeWindow(): void {
  syncMaximizeUi(!state.isMaximized);
  sendWindowAction("maximize");
}

export function applyWindowStyle(style: WindowStyle | string): void {
  state.winStyle = style === "cupertino" ? "cupertino" : "flow";
  try {
    localStorage.setItem("terracorsa_win_style", state.winStyle);
  } catch (_) {}
  const tb = el("titlebar");
  if (tb) {
    tb.classList.toggle("mode-flow", state.winStyle === "flow");
    tb.classList.toggle("mode-cupertino", state.winStyle === "cupertino");
  }
  setText(
    el("win-style-label"),
    state.winStyle === "cupertino"
      ? "settings.general.windowControls.cupertino"
      : "settings.general.windowControls.flow"
  );
}

export function toggleWindowStyle(): void {
  applyWindowStyle(state.winStyle === "flow" ? "cupertino" : "flow");
}

export function hideContextMenu(): void {
  const ctxMenu = el("fd-context-menu");
  if (ctxMenu) ctxMenu.classList.remove("open");
}

/** Whether the context menu is on screen: the click that closes it must not reach the map. */
export function contextMenuIsOpen(): boolean {
  return Boolean(el("fd-context-menu")?.classList.contains("open"));
}

export interface ContextMenuSpec {
  header: string;
  items: ContextMenuItem[];
}

/**
 * Installs Linux/GTK-safe custom context menu handling:
 * - Always suppresses the native WebKit menu in `contextmenu`, without opening `#fd-context-menu`
 *   there (GTK/Wayland fires `contextmenu` on right `mousedown` before camera drag starts).
 * - Tracks right-button `mousedown -> mousemove -> mouseup` and only opens `#fd-context-menu`
 *   on a stationary (`<= 4px`) right `mouseup` outside the menu itself.
 */
export function wireContextMenuHandler(
  buildMenu: (e: MouseEvent, downTarget: Element | null) => ContextMenuSpec | null
): void {
  let rightDown = false;
  let rightDownX = 0;
  let rightDownY = 0;
  let rightDownTarget: Element | null = null;
  let rightMoved = false;

  window.addEventListener(
    "contextmenu",
    (e) => {
      e.preventDefault();
    },
    true
  );

  window.addEventListener(
    "mousedown",
    (e) => {
      if (e.button !== 2) return;
      rightDown = true;
      rightDownX = e.clientX;
      rightDownY = e.clientY;
      rightDownTarget = e.target as Element | null;
      rightMoved = false;
      closeAllDropdowns();
      hideContextMenu();
    },
    true
  );

  window.addEventListener(
    "mousemove",
    (e) => {
      if (!rightDown) return;
      if (Math.hypot(e.clientX - rightDownX, e.clientY - rightDownY) > 4) {
        rightMoved = true;
      }
    },
    true
  );

  window.addEventListener(
    "mouseup",
    (e) => {
      if (e.button !== 2 || !rightDown) return;
      const moved = rightMoved || Math.hypot(e.clientX - rightDownX, e.clientY - rightDownY) > 4;
      const downTarget = rightDownTarget;
      rightDown = false;
      rightDownTarget = null;
      rightMoved = false;

      if (moved) return;

      const checkTarget = downTarget || (e.target as Element | null);
      if (checkTarget?.closest("#fd-context-menu")) {
        return;
      }

      const spec = buildMenu(e, checkTarget);
      if (!spec || spec.items.length === 0) return;
      showContextMenu(e.clientX, e.clientY, spec.header, spec.items);
    },
    true
  );

  window.addEventListener("blur", () => {
    rightDown = false;
    rightDownTarget = null;
    rightMoved = false;
  });
}

export function showContextMenu(
  x: number,
  y: number,
  headerText: string,
  items: ContextMenuItem[]
): void {
  const ctxMenu = el("fd-context-menu");
  if (!ctxMenu) return;
  ctxMenu.innerHTML = "";
  const hdr = document.createElement("div");
  hdr.className = "ctx-header";
  hdr.textContent = headerText;
  ctxMenu.appendChild(hdr);

  for (const item of items) {
    if (item.sep) {
      const sep = document.createElement("div");
      sep.className = "ctx-sep";
      ctxMenu.appendChild(sep);
      continue;
    }
    const btn = document.createElement("button");
    btn.className = "ctx-item";
    btn.type = "button";
    btn.innerHTML = `<svg viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2" stroke-linecap="round" stroke-linejoin="round"><circle cx="12" cy="12" r="3"/></svg><span></span>`;
    const span = btn.querySelector("span");
    if (span) span.textContent = item.label || "";
    btn.addEventListener("click", () => {
      hideContextMenu();
      if (item.action) item.action();
    });
    ctxMenu.appendChild(btn);
  }

  ctxMenu.classList.add("open");
  const rect = ctxMenu.getBoundingClientRect();
  const left = Math.min(x, window.innerWidth - rect.width - 10);
  const top = Math.min(y, window.innerHeight - rect.height - 10);
  ctxMenu.style.left = `${Math.max(8, left)}px`;
  ctxMenu.style.top = `${Math.max(8, top)}px`;
}

export function preventWebViewZoom(targetWindow: Window | Document, getMap: () => any): void {
  targetWindow.addEventListener(
    "wheel",
    (ev) => {
      const e = ev as WheelEvent;
      if (e.ctrlKey || e.metaKey) {
        e.preventDefault();
        const map = getMap();
        const target = e.target as Element | null;
        if (map && state.activeView === "map" && target && target.closest("#map-pane")) {
          const step = e.deltaY < 0 ? 0.5 : -0.5;
          map.setZoom(map.getZoom() + step, { animate: false });
        }
      }
    },
    { passive: false, capture: true }
  );
  for (const evtName of ["gesturestart", "gesturechange", "gestureend"]) {
    targetWindow.addEventListener(
      evtName,
      (e) => {
        e.preventDefault();
      },
      { passive: false, capture: true }
    );
  }
  targetWindow.addEventListener(
    "touchmove",
    (ev) => {
      const e = ev as TouchEvent;
      if (e.touches && e.touches.length > 1) {
        e.preventDefault();
      }
    },
    { passive: false, capture: true }
  );
}

export function wireWindowChrome(): void {
  const isMac = /mac/i.test(navigator.platform || navigator.userAgent || "");
  el("btn-toggle-win-style")?.addEventListener("click", toggleWindowStyle);

  let savedWinStyle: string | null = null;
  try {
    savedWinStyle = localStorage.getItem("terracorsa_win_style");
  } catch (_) {}
  applyWindowStyle(savedWinStyle || (isMac ? "cupertino" : "flow"));

  for (const id of ["win-close", "win-close-flow"]) {
    el(id)?.addEventListener("click", () => sendWindowAction("close"));
  }
  for (const id of ["win-minimize", "win-minimize-flow"]) {
    el(id)?.addEventListener("click", () => sendWindowAction("minimize"));
  }
  for (const id of ["win-maximize", "win-maximize-flow"]) {
    el(id)?.addEventListener("click", toggleMaximizeWindow);
  }

  const titlebar = el("titlebar");
  if (titlebar) {
    // The double click is detected on `mousedown`, not with `dblclick`: the first
    // press hands the pointer to the OS window drag (`drag_window`), and on Windows
    // the webview never sees the second click, so `dblclick` never fires there.
    let lastPress = { at: 0, x: 0, y: 0 };
    titlebar.addEventListener("mousedown", (e) => {
      if (e.button !== 0) return;
      const target = e.target as Element | null;
      if (
        target?.closest(
          "button, input, select, a, .fd-dropdown, .fd-dropdown-menu, .win-controls-cupertino, .win-controls-flow"
        )
      ) {
        return;
      }
      const now = performance.now();
      const isDouble =
        now - lastPress.at < 450 &&
        Math.abs(e.screenX - lastPress.x) < 6 &&
        Math.abs(e.screenY - lastPress.y) < 6;
      lastPress = { at: isDouble ? 0 : now, x: e.screenX, y: e.screenY };
      if (isDouble) {
        e.preventDefault();
        toggleMaximizeWindow();
        return;
      }
      sendWindowAction("drag");
    });
  }
}
