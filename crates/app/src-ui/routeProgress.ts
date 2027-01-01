// SPDX-License-Identifier: AGPL-3.0-or-later

// Progress along the whole generated track, not along the street the camera happens to be on.
// Searching globally for the closest point jumps to parallel or crossing legs; when a previous
// distance along the route is known, the search stays local to that stretch unless the camera
// actually left the corridor.

import type { PreviewRoadLine, PreviewSplinePoint } from "./types";

export interface RouteProgress {
  distanceM: number;
  totalM: number;
  /** 0..100, clamped. */
  percent: number;
}

const DEFAULT_LOCAL_WINDOW_M = 80;
const LOCAL_SNAP_FALLBACK_SQ = 80 * 80;

export function splineTotalMeters(spline: PreviewSplinePoint[]): number {
  if (spline.length === 0) return 0;
  const last = spline[spline.length - 1];
  return Number.isFinite(last.distance) ? Math.max(0, last.distance) : 0;
}

function searchSplineRange(
  spline: PreviewSplinePoint[],
  pos: readonly number[],
  minDistM: number,
  maxDistM: number
): { distanceM: number; distSq: number } {
  let bestDistance = 0;
  let bestSq = Number.POSITIVE_INFINITY;
  for (let i = 0; i < spline.length - 1; i++) {
    const a = spline[i];
    const b = spline[i + 1];
    if (b.distance < minDistM || a.distance > maxDistM) continue;
    const dx = b.pos[0] - a.pos[0];
    const dz = b.pos[2] - a.pos[2];
    const lengthSq = dx * dx + dz * dz;
    const t =
      lengthSq > 1e-9
        ? Math.max(0, Math.min(1, ((pos[0] - a.pos[0]) * dx + (pos[2] - a.pos[2]) * dz) / lengthSq))
        : 0;
    const px = a.pos[0] + dx * t;
    const pz = a.pos[2] + dz * t;
    const sq = (pos[0] - px) ** 2 + (pos[2] - pz) ** 2;
    if (sq < bestSq) {
      bestSq = sq;
      bestDistance = a.distance + (b.distance - a.distance) * t;
    }
  }
  return { distanceM: Math.max(0, bestDistance), distSq: bestSq };
}

/**
 * Distance along `spline` of the point closest to `pos` (only x/z matter). When `hintDistanceM`
 * is provided, searches within `+-localWindowM` around that distance first so parallel roads and
 * crossings do not cause progress jumps.
 */
export function nearestRouteDistance(
  spline: PreviewSplinePoint[],
  pos: readonly number[],
  hintDistanceM?: number,
  localWindowM = DEFAULT_LOCAL_WINDOW_M
): number {
  if (spline.length === 0) return 0;
  if (spline.length === 1) return Math.max(0, spline[0].distance);
  if (typeof hintDistanceM === "number" && Number.isFinite(hintDistanceM)) {
    const win = Math.max(10, localWindowM);
    const local = searchSplineRange(spline, pos, hintDistanceM - win, hintDistanceM + win);
    if (local.distSq <= LOCAL_SNAP_FALLBACK_SQ) {
      return local.distanceM;
    }
  }
  return searchSplineRange(spline, pos, Number.NEGATIVE_INFINITY, Number.POSITIVE_INFINITY).distanceM;
}

/** Position of the camera along the full track, using local search when `hintDistanceM` is given. */
export function routeProgress(
  fullSpline: PreviewSplinePoint[],
  pos: readonly number[],
  hintDistanceM?: number
): RouteProgress {
  const totalM = splineTotalMeters(fullSpline);
  const distanceM = Math.min(totalM, nearestRouteDistance(fullSpline, pos, hintDistanceM));
  const percent = totalM > 0 ? Math.max(0, Math.min(100, (distanceM / totalM) * 100)) : 0;
  return { distanceM, totalM, percent };
}

/**
 * Finds the OSM `ref`/`name` of the road under `pos`. When `preferMainRoute` is true, main-route
 * segments take precedence within `maxDistanceM` so intersections do not flash side-street names.
 */
export function roadNameAtPosition(
  roads: readonly PreviewRoadLine[] | undefined,
  pos: readonly number[],
  preferMainRoute = true,
  maxDistanceM = 45
): string | null {
  if (!roads || roads.length === 0) return null;
  const maxSq = maxDistanceM * maxDistanceM;

  const findBest = (onlyMain: boolean): { name: string; sq: number } | null => {
    let bestName: string | null = null;
    let bestSq = maxSq;
    for (const road of roads) {
      if (onlyMain && !road.is_main_route) continue;
      const pts = road.points;
      if (!pts || pts.length < 2) continue;
      for (let i = 0; i < pts.length - 1; i++) {
        const a = pts[i];
        const b = pts[i + 1];
        const dx = b[0] - a[0];
        const dz = b[2] - a[2];
        const lenSq = dx * dx + dz * dz;
        const t =
          lenSq > 1e-9
            ? Math.max(0, Math.min(1, ((pos[0] - a[0]) * dx + (pos[2] - a[2]) * dz) / lenSq))
            : 0;
        const px = a[0] + dx * t;
        const pz = a[2] + dz * t;
        const sq = (pos[0] - px) ** 2 + (pos[2] - pz) ** 2;
        if (sq < bestSq) {
          const clean = road.name?.trim();
          if (clean) {
            bestSq = sq;
            bestName = clean;
          }
        }
      }
    }
    return bestName ? { name: bestName, sq: bestSq } : null;
  };

  if (preferMainRoute) {
    const main = findBest(true);
    if (main) return main.name;
  }
  return findBest(false)?.name ?? null;
}
