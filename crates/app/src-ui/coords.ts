// SPDX-License-Identifier: AGPL-3.0-or-later

// Coordinates typed into the search bar, so a zone can be set by hand without a geocoder.
// Accepted: four numbers "lat1,lon1,lat2,lon2" (a box, corners in any order) or two numbers
// "lat,lon" (a point, which gets a small box around it). Separators: commas, semicolons or
// spaces; a decimal comma is not accepted because it collides with the list separator.

import type { BBox } from "./types";

/** Half-size of the box built around a single point, in degrees (~1.1 km north-south). */
export const POINT_BOX_HALF_DEG = 0.01;

export interface CoordinateQuery {
  bbox: BBox;
  /** "box" for four numbers, "point" for two. */
  kind: "box" | "point";
}

const NUMBER = /^[+-]?(\d+(\.\d*)?|\.\d+)$/;

function validLat(v: number): boolean {
  return Number.isFinite(v) && v >= -90 && v <= 90;
}

function validLon(v: number): boolean {
  return Number.isFinite(v) && v >= -180 && v <= 180;
}

function round5(v: number): number {
  return Number(v.toFixed(5));
}

/** Parses the search text as coordinates, or returns null when it is a place name. */
export function parseCoordinateQuery(text: string): CoordinateQuery | null {
  const parts = text
    .trim()
    .split(/[\s,;]+/)
    .filter((p) => p.length > 0);
  if (parts.length !== 2 && parts.length !== 4) return null;
  if (!parts.every((p) => NUMBER.test(p))) return null;
  const n = parts.map(Number);

  if (n.length === 2) {
    const [lat, lon] = n;
    if (!validLat(lat) || !validLon(lon)) return null;
    return {
      kind: "point",
      bbox: [
        round5(Math.max(-90, lat - POINT_BOX_HALF_DEG)),
        round5(Math.max(-180, lon - POINT_BOX_HALF_DEG)),
        round5(Math.min(90, lat + POINT_BOX_HALF_DEG)),
        round5(Math.min(180, lon + POINT_BOX_HALF_DEG)),
      ],
    };
  }

  const [lat1, lon1, lat2, lon2] = n;
  if (!validLat(lat1) || !validLat(lat2) || !validLon(lon1) || !validLon(lon2)) return null;
  const minLat = Math.min(lat1, lat2);
  const maxLat = Math.max(lat1, lat2);
  const minLon = Math.min(lon1, lon2);
  const maxLon = Math.max(lon1, lon2);
  if (maxLat - minLat <= 0 || maxLon - minLon <= 0) return null;
  return { kind: "box", bbox: [minLat, minLon, maxLat, maxLon] };
}
