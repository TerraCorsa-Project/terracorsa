// SPDX-License-Identifier: AGPL-3.0-or-later

import { describe, expect, test } from "bun:test";

import {
  CACHE_LIMIT_PRESETS_MB,
  SETTINGS_SECTIONS,
  SETTINGS_SECTION_STORAGE_KEY,
  bindSurfaceCoreToggle,
  catastroBuildingsEnabled,
  formatHighResExtraEstimate,
  handleSettingsKeydown,
  nextTrapFocusIndex,
  normalizeHorizonOption,
  officialRoadsEnabled,
  parseCacheLimitMb,
  resolveSavedSection,
  saveSelectedSection,
  savedProfile,
  surfaceCoreEnabled,
  syncSurfaceCoreToggle,
} from "./settingsModal";

describe("settings modal navigation and keyboard handling", () => {
  test("exposes the five required sections in order", () => {
    expect(SETTINGS_SECTIONS).toEqual([
      "general",
      "quality",
      "cache",
      "regions",
      "advanced",
    ]);
  });

  test("remembers last opened section and tolerates missing or failing localStorage", () => {
    const store = new Map<string, string>();
    const fakeStorage = {
      getItem: (key: string) => store.get(key) ?? null,
      setItem: (key: string, value: string) => {
        store.set(key, value);
      },
    };

    expect(resolveSavedSection(fakeStorage)).toBe("general");
    saveSelectedSection("cache", fakeStorage);
    expect(store.get(SETTINGS_SECTION_STORAGE_KEY)).toBe("cache");
    expect(resolveSavedSection(fakeStorage)).toBe("cache");

    saveSelectedSection("quality", fakeStorage);
    expect(resolveSavedSection(fakeStorage)).toBe("quality");

    fakeStorage.setItem(SETTINGS_SECTION_STORAGE_KEY, "nonexistent");
    expect(resolveSavedSection(fakeStorage)).toBe("general");

    const throwingStorage = {
      getItem: () => {
        throw new Error("quota");
      },
      setItem: () => {
        throw new Error("quota");
      },
    };
    let threw = false;
    try {
      saveSelectedSection("regions", throwingStorage);
    } catch {
      threw = true;
    }
    expect(threw).toBe(false);
    expect(resolveSavedSection(throwingStorage)).toBe("general");
  });

  test("Escape closes settings only when open and no higher dialog is above it", () => {
    let closedCount = 0;
    const closeSettings = () => {
      closedCount += 1;
    };

    expect(
      handleSettingsKeydown({
        key: "Enter",
        settingsOpen: true,
        higherDialogOpen: false,
        closeSettings,
      })
    ).toBe(false);
    expect(
      handleSettingsKeydown({
        key: "Escape",
        settingsOpen: false,
        higherDialogOpen: false,
        closeSettings,
      })
    ).toBe(false);
    expect(
      handleSettingsKeydown({
        key: "Escape",
        settingsOpen: true,
        higherDialogOpen: true,
        closeSettings,
      })
    ).toBe(false);
    expect(closedCount).toBe(0);

    expect(
      handleSettingsKeydown({
        key: "Escape",
        settingsOpen: true,
        higherDialogOpen: false,
        closeSettings,
      })
    ).toBe(true);
    expect(closedCount).toBe(1);
  });

  test("focus trap wraps cleanly on Tab and Shift+Tab", () => {
    expect(nextTrapFocusIndex(0, 4, false)).toBe(1);
    expect(nextTrapFocusIndex(3, 4, false)).toBe(0);
    expect(nextTrapFocusIndex(-1, 4, false)).toBe(0);

    expect(nextTrapFocusIndex(0, 4, true)).toBe(3);
    expect(nextTrapFocusIndex(2, 4, true)).toBe(1);
    expect(nextTrapFocusIndex(-1, 4, true)).toBe(3);
    expect(nextTrapFocusIndex(0, 0, false)).toBe(-1);
  });

  test("parses cache limit presets, horizon options and high-res cost preview", () => {
    expect(CACHE_LIMIT_PRESETS_MB).toEqual([null, 2048, 5120, 10240, 25600]);
    expect(parseCacheLimitMb("none")).toBeNull();
    expect(parseCacheLimitMb("5120")).toBe(5120);
    expect(normalizeHorizonOption(1)).toBe(1);
    expect(normalizeHorizonOption(5)).toBe(5);
    expect(normalizeHorizonOption("8")).toBe(8);
    expect(normalizeHorizonOption(12)).toBe(12);
    expect(normalizeHorizonOption(undefined)).toBe(12);
    expect(normalizeHorizonOption(99)).toBe(12);
    expect(formatHighResExtraEstimate(4, "es")).toContain("red");
    expect(formatHighResExtraEstimate(4, "en")).toContain("network");
  });

  test("the official road network switch is off unless the saved settings say otherwise", () => {
    expect(officialRoadsEnabled(null)).toBe(false);
    expect(officialRoadsEnabled({})).toBe(false);
    expect(officialRoadsEnabled({ official_roads: false })).toBe(false);
    expect(officialRoadsEnabled({ official_roads: true })).toBe(true);
  });

  test("the saved profile comes back, and an old settings file opens with medium", () => {
    expect(savedProfile(null)).toBe("medium");
    expect(savedProfile({})).toBe("medium");
    expect(savedProfile({ profile: "low" })).toBe("low");
    expect(savedProfile({ profile: "fast" })).toBe("fast");
    expect(savedProfile({ profile: "medium" })).toBe("medium");
  });

  test("the Catastro buildings switch is on unless the saved settings say otherwise", () => {
    expect(catastroBuildingsEnabled(null)).toBe(true);
    expect(catastroBuildingsEnabled({})).toBe(true);
    expect(catastroBuildingsEnabled({ fill_catastro_buildings: true })).toBe(true);
    expect(catastroBuildingsEnabled({ fill_catastro_buildings: false })).toBe(false);
  });

  test("the surface core checkbox reflects and updates the setting, on by default", () => {
    expect(surfaceCoreEnabled(null)).toBe(true);
    expect(surfaceCoreEnabled({})).toBe(true);
    expect(surfaceCoreEnabled({ surface_core: true })).toBe(true);
    expect(surfaceCoreEnabled({ surface_core: false })).toBe(false);

    const listeners: Array<() => void> = [];
    const fakeCheckbox = {
      checked: false,
      addEventListener: (type: string, listener: () => void) => {
        if (type === "change") listeners.push(listener);
      },
    };
    const savedUpdates: boolean[] = [];
    bindSurfaceCoreToggle(fakeCheckbox, (enabled) => {
      savedUpdates.push(enabled);
    });

    syncSurfaceCoreToggle(fakeCheckbox, null);
    expect(fakeCheckbox.checked).toBe(true);
    syncSurfaceCoreToggle(fakeCheckbox, { surface_core: false });
    expect(fakeCheckbox.checked).toBe(false);
    syncSurfaceCoreToggle(fakeCheckbox, { surface_core: true });
    expect(fakeCheckbox.checked).toBe(true);

    fakeCheckbox.checked = false;
    listeners.forEach((fn) => fn());
    fakeCheckbox.checked = true;
    listeners.forEach((fn) => fn());
    expect(savedUpdates).toEqual([false, true]);
  });
});
