// SPDX-License-Identifier: AGPL-3.0-or-later

// The list of waypoints and the undo/redo pile behind the 2D map editor. Everything here is pure:
// list edits that never touch the array they are given, one history that remembers the state
// before each edit, and the small bit of geometry needed to know which gap between two waypoints
// a click on the route belongs to. No DOM, no Leaflet, no fetching: it is tested on its own.

import type { LatLon, TrackMode } from "./types";

/** How many edits the map can take back. */
export const MAX_EDITS = 40;

export interface EditHistory<T> {
  past: T[];
  future: T[];
}

/** A step of the history: where the pile ends up and the state that goes with it. */
export interface HistoryStep<T> {
  history: EditHistory<T>;
  state: T;
}

export function emptyHistory<T>(): EditHistory<T> {
  return { past: [], future: [] };
}

/** Remembers `before` as the state to come back to, and throws away whatever could be redone. */
export function recordEdit<T>(
  history: EditHistory<T>,
  before: T,
  max: number = MAX_EDITS
): EditHistory<T> {
  const past = [...history.past, before];
  if (past.length > max) past.shift();
  return { past, future: [] };
}

/** Takes one step back; the state left behind becomes the next thing to redo. */
export function undoEdit<T>(
  history: EditHistory<T>,
  current: T
): HistoryStep<T> | null {
  const previous = history.past[history.past.length - 1];
  if (previous === undefined) return null;
  return {
    history: { past: history.past.slice(0, -1), future: [...history.future, current] },
    state: previous,
  };
}

/** Goes one step forward again after an undo. */
export function redoEdit<T>(
  history: EditHistory<T>,
  current: T
): HistoryStep<T> | null {
  const next = history.future[history.future.length - 1];
  if (next === undefined) return null;
  return {
    history: { past: [...history.past, current], future: history.future.slice(0, -1) },
    state: next,
  };
}

/** Appends a waypoint at the end of the route: the last point is the finish. */
export function addPoint(points: LatLon[], point: LatLon): LatLon[] {
  return [...copyPoints(points), copyPoint(point)];
}

/** Puts waypoint `index` somewhere else, leaving the order of the route as it was. */
export function movePoint(points: LatLon[], index: number, point: LatLon): LatLon[] {
  if (index < 0 || index >= points.length) return copyPoints(points);
  return points.map((current, i) => (i === index ? copyPoint(point) : copyPoint(current)));
}

/** Takes out waypoint `index`; any other index leaves the route as it is. */
export function deletePoint(points: LatLon[], index: number): LatLon[] {
  if (index < 0 || index >= points.length) return copyPoints(points);
  return points.filter((_, i) => i !== index).map(copyPoint);
}

/** Puts a new waypoint in the gap after `afterIndex`, between those two points and not at the end. */
export function insertPointAfter(points: LatLon[], afterIndex: number, point: LatLon): LatLon[] {
  const next = copyPoints(points);
  const at = Math.max(0, Math.min(points.length, afterIndex + 1));
  next.splice(at, 0, copyPoint(point));
  return next;
}

/**
 * Splice index for a point dropped on the route: the gap between two waypoints the click falls
 * in, using the snapped route when there is one so a bend is measured along the road.
 */
export function insertionIndexAt(points: LatLon[], click: LatLon, route: LatLon[]): number {
  if (points.length < 2) return points.length;
  const geometry = route.length >= 2 ? route : points;
  const anchors = points.map((point) => nearestIndex(geometry, point));
  let bestGap = 0;
  let bestDistance = Number.POSITIVE_INFINITY;
  for (let gap = 0; gap < points.length - 1; gap += 1) {
    const from = anchors[gap];
    const to = anchors[gap + 1];
    const span =
      to > from
        ? geometry.slice(from, to + 1)
        : [points[gap], points[gap + 1]];
    const distance = spanDistanceM(click, span);
    if (distance < bestDistance) {
      bestDistance = distance;
      bestGap = gap;
    }
  }
  return bestGap + 1;
}

/**
 * Whether the router must be asked for the road again. A route is always drawn from the snapped
 * line or not at all: with waypoints on the map and a mode that follows roads, every change to
 * the list has to go through `/api/snap-route`.
 */
export function routeNeedsSnap(mode: TrackMode, points: LatLon[]): boolean {
  return mode !== "freeroam" && points.length > 0;
}

function copyPoint(point: LatLon): LatLon {
  return [point[0], point[1]];
}

function copyPoints(points: LatLon[]): LatLon[] {
  return points.map(copyPoint);
}

const METERS_PER_DEGREE = 111_111;

/** Local planar coordinates in metres around `reference`, close enough for a box of a few km. */
function localMeters(reference: LatLon, point: LatLon): [number, number] {
  const cosLat = Math.cos((reference[0] * Math.PI) / 180);
  return [
    (point[0] - reference[0]) * METERS_PER_DEGREE,
    (point[1] - reference[1]) * METERS_PER_DEGREE * cosLat,
  ];
}

function pointDistanceM(reference: LatLon, point: LatLon): number {
  const [x, y] = localMeters(reference, point);
  return Math.hypot(x, y);
}

function segmentDistanceM(click: LatLon, from: LatLon, to: LatLon): number {
  const [ax, ay] = localMeters(click, from);
  const [bx, by] = localMeters(click, to);
  const dx = bx - ax;
  const dy = by - ay;
  const lengthSq = dx * dx + dy * dy;
  const t = lengthSq === 0 ? 0 : Math.max(0, Math.min(1, -(ax * dx + ay * dy) / lengthSq));
  return Math.hypot(ax + t * dx, ay + t * dy);
}

function spanDistanceM(click: LatLon, span: LatLon[]): number {
  if (span.length === 1) return pointDistanceM(click, span[0]);
  let best = Number.POSITIVE_INFINITY;
  for (let i = 0; i < span.length - 1; i += 1) {
    best = Math.min(best, segmentDistanceM(click, span[i], span[i + 1]));
  }
  return best;
}

function nearestIndex(points: LatLon[], target: LatLon): number {
  let best = 0;
  let bestDistance = Number.POSITIVE_INFINITY;
  for (let i = 0; i < points.length; i += 1) {
    const distance = pointDistanceM(target, points[i]);
    if (distance < bestDistance) {
      bestDistance = distance;
      best = i;
    }
  }
  return best;
}
