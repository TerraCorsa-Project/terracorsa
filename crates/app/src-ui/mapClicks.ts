// SPDX-License-Identifier: AGPL-3.0-or-later

// What a left click on the 2D map means, and when the waypoint it asks for may land. It lives on
// its own so the rules can be tested without a browser: the click that only closes the context
// menu never drops a waypoint, the wheel button is not the left button, and the two clicks of a
// double click (which only zooms) never leave two points behind.

import type { LatLon, MapToolKind } from "./types";

export type MapClickIntent =
  | "close-menu"
  | "ignore"
  | "street-view"
  | "center-box"
  | "place-point";

export interface MapClickContext {
  contextMenuOpen: boolean;
  /** A waypoint was being dragged a moment ago: that click belongs to the drag. */
  pointDragJustEnded: boolean;
  shiftKey: boolean;
  tool: MapToolKind;
  streetViewPin: boolean;
  /** `MouseEvent.button` of the click that reached the map: only the left one places a point. */
  button: number;
}

export function mapClickIntent(context: MapClickContext): MapClickIntent {
  // The click that closes the menu is spent on the menu, whatever the tool was doing.
  if (context.contextMenuOpen) return "close-menu";
  // The wheel button is a pan, not a waypoint.
  if (context.button !== 0) return "ignore";
  if (context.pointDragJustEnded) return "ignore";
  if (context.shiftKey || context.tool === "draw-bbox") return "ignore";
  if (context.streetViewPin || context.tool === "streetview") return "street-view";
  if (context.tool === "center") return "center-box";
  return "place-point";
}

/** How long a click waits to find out whether a second one makes it a double click. */
export const DOUBLE_CLICK_MS = 250;

/**
 * Two clicks further apart than this are two different waypoints, never a double click: the
 * browser only fires one when the second click lands within a few pixels of the first.
 */
export const CLICK_CLUSTER_DEG = 0.0005;

/** Where the waiting period is kept; the tests bring their own, the map uses `window`. */
export interface ClickScheduler {
  setTimeout(handler: () => void, ms: number): number;
  clearTimeout(id: number): void;
}

/**
 * Holds the waypoints single clicks ask for until it is clear that no double click is coming: the
 * double click only zooms, so the two clicks of that gesture must not leave two points behind,
 * while two quick clicks on different spots are two waypoints as usual.
 */
export interface RouteClickGate {
  /** A click that would place a waypoint: it lands when the wait has passed. */
  single(lat: number, lon: number): void;
  /** A double click throws away the clicks of that gesture, and only those. */
  double(lat: number, lon: number): void;
  /** Another tool, a drag or a menu takes over: nothing lands afterwards. */
  cancel(): void;
}

export function createRouteClickGate(
  place: (lat: number, lon: number) => void,
  scheduler: ClickScheduler,
  delayMs: number = DOUBLE_CLICK_MS
): RouteClickGate {
  const pending = new Map<number, LatLon>();

  const cancel = (): void => {
    for (const id of [...pending.keys()]) {
      scheduler.clearTimeout(id);
    }
    pending.clear();
  };

  return {
    single(lat: number, lon: number): void {
      const point: LatLon = [lat, lon];
      const id = scheduler.setTimeout(() => {
        pending.delete(id);
        place(point[0], point[1]);
      }, delayMs);
      pending.set(id, point);
    },
    double(lat: number, lon: number): void {
      for (const [id, point] of [...pending]) {
        if (!isSameSpot(point, [lat, lon])) continue;
        scheduler.clearTimeout(id);
        pending.delete(id);
      }
    },
    cancel,
  };
}

function isSameSpot(a: LatLon, b: LatLon): boolean {
  return Math.abs(a[0] - b[0]) < CLICK_CLUSTER_DEG && Math.abs(a[1] - b[1]) < CLICK_CLUSTER_DEG;
}
