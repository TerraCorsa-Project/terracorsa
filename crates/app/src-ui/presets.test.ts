// SPDX-License-Identifier: AGPL-3.0-or-later

// The zone selector must stop naming a preset as soon as the box is no longer that preset's, and
// the preset's waypoints must not travel with another box into the build request.

import { describe, expect, test } from "bun:test";
import { isValidZone, PRESETS, resolveZone } from "./presets";
import type { BBox, LatLon } from "./types";

const NAVACERRADA = PRESETS.navacerrada;
const TERUEL = PRESETS.teruel;
/** A box that belongs to no preset (the "search / ?bbox= / drawn" case). */
const OTHER_BOX: BBox = [40.1, -3.1, 40.11, -3.09];

describe("resolveZone", () => {
  test("a preset box keeps the preset and its waypoints", () => {
    const zone = resolveZone(
      [...NAVACERRADA.bbox] as BBox,
      "navacerrada",
      NAVACERRADA.points.map((p) => [...p] as LatLon)
    );
    expect(zone.preset).toBe("navacerrada");
    expect(zone.points).toEqual(NAVACERRADA.points);
    expect(zone.droppedPresetPoints).toBe(false);
  });

  test("another box turns the preset into a custom zone and drops its waypoints", () => {
    const zone = resolveZone(
      OTHER_BOX,
      "navacerrada",
      NAVACERRADA.points.map((p) => [...p] as LatLon)
    );
    expect(zone.preset).toBe("custom");
    expect(zone.points).toEqual([]);
    expect(zone.droppedPresetPoints).toBe(true);
  });

  test("a box that is another preset's takes that preset and drops the previous waypoints", () => {
    const zone = resolveZone(
      [...TERUEL.bbox] as BBox,
      "navacerrada",
      NAVACERRADA.points.map((p) => [...p] as LatLon)
    );
    expect(zone.preset).toBe("teruel");
    expect(zone.points).toEqual([]);
    expect(zone.droppedPresetPoints).toBe(true);
  });

  test("a custom zone keeps the waypoints its user placed inside the box", () => {
    const inside: LatLon = [OTHER_BOX[0] + 0.005, OTHER_BOX[1] + 0.005];
    const zone = resolveZone(OTHER_BOX, "custom", [inside]);
    expect(zone.preset).toBe("custom");
    expect(zone.points).toEqual([inside]);
    expect(zone.droppedPresetPoints).toBe(false);
  });
});

describe("saved zone validation", () => {
  test("a real box with waypoints is restored", () => {
    expect(isValidZone([40.89, -3.71, 40.91, -3.69], [[40.9, -3.7]])).toBe(true);
    expect(isValidZone([40.89, -3.71, 40.91, -3.69], [])).toBe(true);
  });

  test("a corrupt or inverted box from the config is ignored", () => {
    expect(isValidZone([40.99, -3.7, 40.9, -3.6], [])).toBe(false);
    expect(isValidZone([40.89, -3.71, 40.91, -3.69], [[400, -3.7]])).toBe(false);
    expect(isValidZone([NaN, 0, 1, 1], [])).toBe(false);
  });
});
