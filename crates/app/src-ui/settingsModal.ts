// SPDX-License-Identifier: AGPL-3.0-or-later

// Settings modal navigation, remembered section, Escape key precedence and focus trap.

import type { HorizonKm, ResourceProfileId, SettingsSectionId } from "./types";

export const SETTINGS_SECTIONS: readonly SettingsSectionId[] = [
  "general",
  "quality",
  "cache",
  "regions",
  "advanced",
];

export const SETTINGS_SECTION_STORAGE_KEY = "terracorsa_settings_section";
export const CACHE_LIMIT_PRESETS_MB: readonly (number | null)[] = [
  null,
  2048,
  5120,
  10240,
  25600,
];

export function isSettingsSectionId(raw: string | null | undefined): raw is SettingsSectionId {
  return Boolean(raw && (SETTINGS_SECTIONS as readonly string[]).includes(raw));
}

function defaultStorage(): Storage | null {
  try {
    return typeof localStorage !== "undefined" ? localStorage : null;
  } catch {
    return null;
  }
}

export function resolveSavedSection(
  storage: Pick<Storage, "getItem"> | null = defaultStorage()
): SettingsSectionId {
  try {
    const raw = storage?.getItem(SETTINGS_SECTION_STORAGE_KEY);
    return isSettingsSectionId(raw) ? raw : "general";
  } catch {
    return "general";
  }
}

export function saveSelectedSection(
  section: SettingsSectionId,
  storage: Pick<Storage, "setItem"> | null = defaultStorage()
): void {
  try {
    storage?.setItem(SETTINGS_SECTION_STORAGE_KEY, section);
  } catch {
    // Ignore storage errors (private mode or sandboxed WebView).
  }
}

export interface SettingsKeydownInput {
  key: string;
  settingsOpen: boolean;
  higherDialogOpen: boolean;
  closeSettings: () => void;
}

/**
 * Handles `Escape` for the settings modal: higher dialogs take precedence and close first.
 * Returns `true` when this handler closed the settings modal.
 */
export function handleSettingsKeydown(input: SettingsKeydownInput): boolean {
  if (input.key !== "Escape") return false;
  if (!input.settingsOpen || input.higherDialogOpen) return false;
  input.closeSettings();
  return true;
}

export function nextTrapFocusIndex(
  currentIndex: number,
  total: number,
  shiftKey: boolean
): number {
  if (total <= 0) return -1;
  if (shiftKey) {
    if (currentIndex <= 0) return total - 1;
    return currentIndex - 1;
  }
  if (currentIndex < 0 || currentIndex >= total - 1) return 0;
  return currentIndex + 1;
}

export function parseCacheLimitMb(raw: string | null | undefined): number | null {
  if (!raw || raw === "none") return null;
  const num = Number(raw);
  if (!Number.isFinite(num) || num <= 0) return null;
  return Math.round(num);
}

/** The horizon radius to show and save; without a valid one, the 12 km the generator uses. */
export function normalizeHorizonOption(raw: unknown): HorizonKm {
  const options: HorizonKm[] = [1, 3, 5, 8, 12];
  return options.find((km) => raw === km || raw === String(km)) ?? 12;
}

/**
 * The official road network switch: off unless the saved settings say otherwise, because the
 * first build in each area can take up to two minutes longer than one that only reads OSM.
 */
export function officialRoadsEnabled(settings: { official_roads?: boolean } | null): boolean {
  return settings?.official_roads ?? false;
}

/**
 * The Catastro buildings switch: on unless the saved settings say otherwise, because the houses
 * OSM does not map are exactly the town that comes out empty.
 */
export function catastroBuildingsEnabled(
  settings: { fill_catastro_buildings?: boolean } | null,
): boolean {
  return settings?.fill_catastro_buildings ?? true;
}

/**
 * The experimental surface core switch: on unless the saved settings say otherwise, while
 * the single-mesh surface is being tested.
 */
export function surfaceCoreEnabled(
  settings: { surface_core?: boolean } | null,
): boolean {
  return settings?.surface_core ?? true;
}

/**
 * The resource profile the app opens with: the one saved last time, or the default when the
 * settings file has no profile yet or carries one this version does not know.
 */
export function savedProfile(
  settings: { profile?: ResourceProfileId } | null,
): ResourceProfileId {
  const profile = settings?.profile;
  return profile === "low" || profile === "medium" || profile === "fast"
    ? profile
    : "medium";
}

export interface CheckboxLike {
  checked: boolean;
}

export interface ChangeListenableCheckbox extends CheckboxLike {
  addEventListener(type: string, listener: () => void): void;
}

export function syncSurfaceCoreToggle(
  toggle: CheckboxLike | null,
  settings: { surface_core?: boolean } | null,
  isFocused = false,
): void {
  if (toggle && !isFocused) {
    toggle.checked = surfaceCoreEnabled(settings);
  }
}

export function bindSurfaceCoreToggle(
  toggle: ChangeListenableCheckbox | null,
  onChange: (enabled: boolean) => void,
): void {
  toggle?.addEventListener("change", () => {
    onChange(Boolean(toggle.checked));
  });
}

export function formatHighResExtraEstimate(areaKm2: number, lang: "es" | "en"): string {
  const safeArea = Number.isFinite(areaKm2) && areaKm2 > 0 ? areaKm2 : 4;
  // Level-17 strip is roughly +35% photo time and ~+12 MB disk per typical corridor.
  const extraSecs = Math.max(4, Math.round(safeArea * 1.1));
  const extraMb = Math.max(8, Math.round(safeArea * 3.0));
  return lang === "es"
    ? `+~${extraSecs} s red · +~${extraMb} MB disco`
    : `+~${extraSecs}s network · +~${extraMb} MB disk`;
}

export function activateSettingsSection(
  section: SettingsSectionId,
  root: ParentNode = document,
  persist = true
): SettingsSectionId {
  const chosen = isSettingsSectionId(section) ? section : "general";
  root.querySelectorAll<HTMLElement>("[data-settings-section]").forEach((btn) => {
    const active = btn.dataset.settingsSection === chosen;
    btn.classList.toggle("active", active);
    btn.setAttribute("aria-selected", active ? "true" : "false");
  });
  root.querySelectorAll<HTMLElement>("[data-settings-pane]").forEach((pane) => {
    const active = pane.dataset.settingsPane === chosen;
    pane.classList.toggle("active", active);
    pane.hidden = !active;
  });
  if (persist) {
    saveSelectedSection(chosen);
  }
  return chosen;
}

function focusableElementsIn(container: HTMLElement): HTMLElement[] {
  const selector = [
    "button:not([disabled])",
    "[href]",
    "input:not([disabled])",
    "textarea:not([disabled])",
    "[tabindex]:not([tabindex='-1'])",
  ].join(", ");
  return Array.from(container.querySelectorAll<HTMLElement>(selector)).filter(
    (node) => !node.closest("[hidden]") && !node.classList.contains("hidden")
  );
}

export function focusFirstInSettings(card: HTMLElement | null): void {
  if (!card) return;
  const activeTab = card.querySelector<HTMLElement>("[data-settings-section].active");
  if (activeTab) {
    activeTab.focus();
    return;
  }
  const first = focusableElementsIn(card)[0];
  first?.focus();
}

export function trapFocusInSettings(card: HTMLElement | null, event: KeyboardEvent): void {
  if (!card || event.key !== "Tab") return;
  const items = focusableElementsIn(card);
  if (items.length === 0) return;
  const active = document.activeElement as HTMLElement | null;
  const idx = active ? items.indexOf(active) : -1;
  const nextIdx = nextTrapFocusIndex(idx, items.length, event.shiftKey);
  if (nextIdx >= 0 && items[nextIdx]) {
    event.preventDefault();
    items[nextIdx].focus();
  }
}
