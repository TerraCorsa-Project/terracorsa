// SPDX-License-Identifier: AGPL-3.0-or-later

import { currentLang } from "./i18n";
import type { BBox, PresetConfig, TrackMode } from "./types";

export const PRESETS: Record<string, PresetConfig> = {
  morcuera: {
    name: "puerto_de_la_morcuera",
    mode: "rally",
    bbox: [40.823, -3.848, 40.843, -3.82],
    points: [
      [40.826, -3.845],
      [40.833, -3.834],
      [40.84, -3.824],
    ],
  },
  navacerrada: {
    name: "puerto_navacerrada",
    mode: "rally",
    bbox: [40.768, -4.022, 40.798, -3.992],
    points: [
      [40.771, -4.018],
      [40.781, -4.009],
      [40.794, -3.997],
    ],
  },
  teruel: {
    name: "teruel_centro",
    mode: "rally",
    bbox: [40.3360, -1.1150, 40.3510, -1.0980],
    points: [
      [40.3425, -1.1072],
      [40.3458, -1.1020],
    ],
  },
  cotos: {
    name: "cotos_rascafria",
    mode: "rally",
    bbox: [40.8500, -3.9700, 40.8800, -3.9300],
    points: [
      [40.8590, -3.9630],
      [40.8700, -3.9480],
    ],
  },
  atazar: {
    name: "presa_el_atazar",
    mode: "rally",
    bbox: [40.8980, -3.4880, 40.9220, -3.4560],
    points: [
      [40.9035, -3.4820],
      [40.9165, -3.4620],
    ],
  },
  cobena: {
    name: "cobena_daganzo",
    mode: "rally",
    bbox: [40.5620, -3.5120, 40.5800, -3.4750],
    points: [
      [40.5670, -3.5050],
      [40.5735, -3.4820],
    ],
  },
  castellana: {
    name: "madrid_castellana_gp",
    mode: "circuit",
    bbox: [40.425, -3.697, 40.443, -3.683],
    points: [
      [40.428, -3.691],
      [40.439, -3.690],
      [40.439, -3.686],
      [40.428, -3.687],
    ],
  },
  guadarrama: {
    name: "guadarrama_freeroam",
    mode: "freeroam",
    bbox: [40.735, -4.055, 40.775, -4.005],
    points: [
      [40.738, -4.050],
      [40.772, -4.050],
      [40.772, -4.010],
      [40.738, -4.010],
    ],
  },
};

export const DEFAULT_GRID_BY_MODE: Record<TrackMode, number> = {
  rally: 2,
  circuit: 12,
  freeroam: 16,
};

export const CUSTOM_ZONE = "custom";

/** True when both boxes are the same to 1e-6 degrees (the precision the map works at). */
export function bboxEquals(a: BBox, b: BBox): boolean {
  return a.every((value, index) => Math.abs(value - b[index]) < 1e-6);
}

/** True when a box and its waypoints read from the config are safe to restore. */
export function isValidZone(bbox: BBox, points: [number, number][]): boolean {
  if (bbox.length !== 4 || !bbox.every((value) => Number.isFinite(value))) return false;
  const [minLat, minLon, maxLat, maxLon] = bbox;
  if (minLat < -90 || maxLat > 90 || minLon < -180 || maxLon > 180) return false;
  if (minLat >= maxLat || minLon >= maxLon) return false;
  if (points.length > 256) return false;
  return points.every(
    ([lat, lon]) =>
      Number.isFinite(lat) &&
      Number.isFinite(lon) &&
      lat >= -90 &&
      lat <= 90 &&
      lon >= -180 &&
      lon <= 180
  );
}

/** Key of the preset whose box this is, if any. */
export function presetForBbox(bbox: BBox): string | null {
  const match = Object.entries(PRESETS).find(([, preset]) => bboxEquals(preset.bbox, bbox));
  return match ? match[0] : null;
}

export interface ZoneResolution {
  preset: string;
  /** Waypoints to keep: a preset's only while the box is still that preset's box. */
  points: [number, number][];
  /** True when the box stopped being the preset's and its waypoints were dropped. */
  droppedPresetPoints: boolean;
}

/**
 * Decides which zone a box belongs to. A preset keeps its name and its waypoints only while the
 * box is still exactly the preset's: any other box is a custom zone, and the preset's waypoints
 * must not travel with it to the build request.
 */
export function resolveZone(
  bbox: BBox,
  presetKey: string,
  points: [number, number][]
): ZoneResolution {
  const copy = () => points.map((p) => [p[0], p[1]] as [number, number]);
  const matched = presetForBbox(bbox);
  if (matched) {
    if (presetKey === matched) {
      return { preset: matched, points: copy(), droppedPresetPoints: false };
    }
    if (presetKey === CUSTOM_ZONE) {
      return {
        preset: matched,
        points: points.filter(([lat, lon]) => isPointInBbox(lat, lon, bbox)).map((p) => [p[0], p[1]]),
        droppedPresetPoints: false,
      };
    }
    return { preset: matched, points: [], droppedPresetPoints: points.length > 0 };
  }
  const hadPresetPoints = presetKey !== CUSTOM_ZONE && PRESETS[presetKey] !== undefined;
  return {
    preset: CUSTOM_ZONE,
    points: hadPresetPoints ? [] : copy(),
    droppedPresetPoints: hadPresetPoints && points.length > 0,
  };
}

export function haversineKm(lat1: number, lon1: number, lat2: number, lon2: number): number {
  const toRad = (d: number) => (d * Math.PI) / 180;
  const rKm = 6371;
  const dLat = toRad(lat2 - lat1);
  const dLon = toRad(lon2 - lon1);
  const a =
    Math.sin(dLat / 2) ** 2 +
    Math.cos(toRad(lat1)) * Math.cos(toRad(lat2)) * Math.sin(dLon / 2) ** 2;
  return 2 * rKm * Math.atan2(Math.sqrt(a), Math.sqrt(1 - a));
}

export function centerBboxAt(lat: number, lon: number, spanKm = 2.5): BBox {
  const halfLat = spanKm / 2 / 111.32;
  const halfLon = spanKm / 2 / (111.32 * Math.max(0.25, Math.cos((lat * Math.PI) / 180)));
  return [
    Number((lat - halfLat).toFixed(5)),
    Number((lon - halfLon).toFixed(5)),
    Number((lat + halfLat).toFixed(5)),
    Number((lon + halfLon).toFixed(5)),
  ];
}

export function isPointInBbox(lat: number, lon: number, bbox: BBox): boolean {
  return lat >= bbox[0] && lat <= bbox[2] && lon >= bbox[1] && lon <= bbox[3];
}

export function coordsSlug(lat: number, lon: number): string {
  const f = (n: number) => n.toFixed(2).replace("-", "m").replace(".", "_");
  return `${currentLang() === "es" ? "zona" : "area"}_${f(lat)}_${f(lon)}`;
}

export function slugifyPlaceName(raw: string): string {
  return raw
    .split(",")[0]
    .toLowerCase()
    .normalize("NFD")
    .replace(/[\u0300-\u036f]/g, "")
    .replace(/[^a-z0-9]+/g, "_")
    .replace(/^_|_$/g, "");
}

export function extractItemTitle(item: HTMLElement): string {
  const copySpan = item.querySelector("span:not(.led-dot)");
  if (copySpan) {
    const direct = Array.from(copySpan.childNodes)
      .filter((n) => n.nodeType === Node.TEXT_NODE)
      .map((n) => n.textContent || "")
      .join("")
      .trim();
    return direct || (copySpan.textContent || "").trim();
  }
  return (item.textContent || "").trim();
}
