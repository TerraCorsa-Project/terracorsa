// SPDX-License-Identifier: AGPL-3.0-or-later

// The text code that carries a track from one person to another, and back. Same format the Rust
// side reads in `crates/pipeline/src/share_code.rs`, so a code written here opens there and the
// other way round: one line of plain text with the mode, the points (or the free roam box) and
// the few settings that belong to the route.
//
//   terracorsa:v1/tramo/40.17000,-5.41600;40.18740,-5.53310
//   terracorsa:v1/circuito/lat,lon;…;lat,lon            (the last point repeats the first)
//   terracorsa:v1/libre/min_lat,min_lon,max_lat,max_lon
//   terracorsa:v1/tramo/…?nombre=…&perfil=fast&estilo=carretera
//
// Everything here is pure: no DOM, no fetch, no Leaflet. It is tested on its own.

import type { LatLon, RouteStyle, TrackMode } from "./types";

/** Every code starts with this. */
export const CODE_PREFIX = "terracorsa:";
/** Format version written by `encodeRouteCode`. */
export const CODE_VERSION = 1;
/** A circuit whose first and last point are further apart than this does not close, in metres. */
export const CIRCUIT_CLOSE_TOLERANCE_M = 5;

export type CodeMode = "stage" | "circuit" | "freeroam";

/** What a code carries, already in the shapes the map works with. */
export interface RouteCode {
  mode: CodeMode;
  /** Stage and circuit points, in order. Empty for free roam. */
  points: LatLon[];
  /** `[minLat, minLon, maxLat, maxLon]` of a free roam zone. */
  bbox: [number, number, number, number] | null;
  name: string | null;
  profile: string | null;
  style: RouteStyle | null;
  /** What the reader is told about the code; nothing is fixed silently. */
  warnings: CodeWarning[];
}

/** A circuit that the code leaves open. */
export interface CodeWarning {
  kind: "circuit_not_closed";
  gapM: number;
}

/** Why a text is not a code. The message is an i18n key plus its parameters. */
export interface CodeError {
  key:
    | "code.error.prefix"
    | "code.error.version"
    | "code.error.mode"
    | "code.error.payload"
    | "code.error.points"
    | "code.error.point"
    | "code.error.range"
    | "code.error.box"
    | "code.error.emptyBox"
    | "code.error.profile"
    | "code.error.style";
  params: Record<string, string | number>;
}

const MODE_WIRE: Record<CodeMode, string> = {
  stage: "tramo",
  circuit: "circuito",
  freeroam: "libre",
};

const STYLE_WIRE: Record<RouteStyle, string> = {
  auto: "auto",
  full_road: "carretera",
  urban_circuit: "urbano",
  mixed_gravel: "mixto",
};

const MODES: Record<string, CodeMode> = {
  tramo: "stage",
  stage: "stage",
  rally: "stage",
  circuito: "circuit",
  circuit: "circuit",
  loop: "circuit",
  libre: "freeroam",
  freeroam: "freeroam",
  "free-roam": "freeroam",
  free: "freeroam",
};

/** Accepted spellings of a resource mode, mapped to the id the app uses. */
const PROFILES: Record<string, string> = {
  low: "low",
  medium: "medium",
  fast: "fast",
  tranquilo: "low",
  equilibrado: "medium",
  "a-tope": "fast",
  "a tope": "fast",
  quiet: "low",
  balanced: "medium",
  full: "fast",
};

const STYLES: Record<string, RouteStyle> = {
  auto: "auto",
  carretera: "full_road",
  full_road: "full_road",
  fullroad: "full_road",
  road: "full_road",
  mixto: "mixed_gravel",
  mixed_gravel: "mixed_gravel",
  mixedgravel: "mixed_gravel",
  mixed: "mixed_gravel",
  gravel: "mixed_gravel",
  urbano: "urban_circuit",
  urban_circuit: "urban_circuit",
  urbancircuit: "urban_circuit",
  urban: "urban_circuit",
};

/** What the map sets when a code is pasted: the mode, the points or the box, and the settings. */
export interface CodeApplication {
  mode: TrackMode;
  points: LatLon[];
  bbox: [number, number, number, number] | null;
  style: RouteStyle | null;
  profile: string | null;
  name: string | null;
}

/** The changes a pasted code asks for, ready to be applied to the map. */
export function codeApplication(route: RouteCode): CodeApplication {
  return {
    mode: modeForCode(route.mode),
    points: route.points.map((point): LatLon => [point[0], point[1]]),
    bbox: route.bbox,
    style: route.style,
    profile: route.profile,
    name: route.name,
  };
}

/** Mode the map needs for a code. */
export function modeForCode(mode: CodeMode): TrackMode {
  switch (mode) {
    case "stage":
      return "rally";
    case "circuit":
      return "circuit";
    case "freeroam":
      return "freeroam";
  }
}

/** The code of the track on the map, ready to be sent to someone. */
export function encodeRouteCode(input: {
  mode: TrackMode;
  points: LatLon[];
  bbox: [number, number, number, number];
  name?: string | null;
  profile?: string | null;
  style?: RouteStyle | null;
}): { code: string | null; error: null } | { code: null; error: CodeError } {
  const mode: CodeMode =
    input.mode === "freeroam" ? "freeroam" : input.mode === "circuit" ? "circuit" : "stage";
  let head = `${CODE_PREFIX}v${CODE_VERSION}/${MODE_WIRE[mode]}/`;
  if (mode === "freeroam") {
    head += input.bbox.map((value) => trimCoordinate(value)).join(",");
  } else {
    if (input.points.length < (mode === "circuit" ? 3 : 2)) {
      return {
        code: null,
        error: {
          key: "code.error.points",
          params: { mode: mode === "circuit" ? "circuito" : "tramo", found: input.points.length },
        },
      };
    }
    head += input.points.map((point) => formatPoint(point)).join(";");
  }
  const params: string[] = [];
  const name = (input.name ?? "").trim();
  if (name) params.push(`nombre=${percentEncode(name)}`);
  const profile = (input.profile ?? "").trim();
  if (profile) params.push(`perfil=${percentEncode(profile)}`);
  if (input.style) params.push(`estilo=${STYLE_WIRE[input.style]}`);
  return { code: params.length ? `${head}?${params.join("&")}` : head, error: null };
}

/** Reads a code back, or says why the text is not one. */
export function parseRouteCode(text: string): { route: RouteCode; error: null } | { route: null; error: CodeError } {
  const trimmed = text.trim();
  if (trimmed.toLowerCase().slice(0, CODE_PREFIX.length) !== CODE_PREFIX) {
    return { route: null, error: { key: "code.error.prefix", params: {} } };
  }
  let rest = trimmed.slice(CODE_PREFIX.length);

  const versionMatch = /^[vV](\d+)\//.exec(rest);
  if (versionMatch) {
    const version = Number(versionMatch[1]);
    if (version > CODE_VERSION) {
      return {
        route: null,
        error: { key: "code.error.version", params: { version: `v${version}` } },
      };
    }
    rest = rest.slice(versionMatch[0].length);
  }

  const [path, query = ""] = splitOnce(rest, "?");
  const slash = path.indexOf("/");
  if (slash < 0) {
    return { route: null, error: { key: "code.error.payload", params: {} } };
  }
  const modeName = path.slice(0, slash).trim().toLowerCase();
  const payload = path.slice(slash + 1);
  const mode = MODES[modeName];
  if (!mode) {
    return {
      route: null,
      error: { key: "code.error.mode", params: { mode: modeName || "—" } },
    };
  }

  const route: RouteCode = {
    mode,
    points: [],
    bbox: null,
    name: null,
    profile: null,
    style: null,
    warnings: [],
  };

  if (mode === "freeroam") {
    const box = parseBox(payload);
    if ("error" in box) return { route: null, error: box.error };
    route.bbox = box.value;
  } else {
    const points = parsePoints(payload);
    if ("error" in points) return { route: null, error: points.error };
    route.points = points.value;
    const needed = mode === "circuit" ? 3 : 2;
    if (route.points.length < needed) {
      return {
        route: null,
        error: {
          key: "code.error.points",
          params: { mode: mode === "circuit" ? "circuito" : "tramo", found: route.points.length },
        },
      };
    }
    if (mode === "circuit") {
      const first = route.points[0];
      const last = route.points[route.points.length - 1];
      const gap = distanceM(first, last);
      if (gap > CIRCUIT_CLOSE_TOLERANCE_M) {
        route.warnings.push({ kind: "circuit_not_closed", gapM: Math.round(gap) });
        route.points.push([first[0], first[1]]);
      }
    }
  }

  for (const pair of query.split("&")) {
    const trimmedPair = pair.trim();
    if (!trimmedPair) continue;
    const [rawKey, rawValue = ""] = splitOnce(trimmedPair, "=");
    const key = percentDecode(rawKey).trim();
    const value = percentDecode(rawValue);
    if (key === "nombre") {
      const name = value.trim();
      if (name) route.name = name;
    } else if (key === "perfil") {
      const profile = PROFILES[value.trim().toLowerCase()];
      if (!profile) {
        return { route: null, error: { key: "code.error.profile", params: { profile: value } } };
      }
      route.profile = profile;
    } else if (key === "estilo") {
      const style = STYLES[value.trim().toLowerCase()];
      if (!style) {
        return { route: null, error: { key: "code.error.style", params: { style: value } } };
      }
      route.style = style;
    }
  }

  return { route, error: null };
}

/** Great-circle distance between two points, in metres. */
export function distanceM(from: LatLon, to: LatLon): number {
  const lat = ((from[0] + to[0]) / 2) * (Math.PI / 180);
  const dx = (to[1] - from[1]) * Math.cos(lat) * 111_111;
  const dy = (to[0] - from[0]) * 111_111;
  return Math.hypot(dx, dy);
}

function formatPoint(point: LatLon): string {
  return `${trimCoordinate(point[0])},${trimCoordinate(point[1])}`;
}

function trimCoordinate(value: number): string {
  return value.toFixed(5);
}

function parsePoints(payload: string): { value: LatLon[] } | { error: CodeError } {
  const out: LatLon[] = [];
  for (const raw of payload.split(";")) {
    const text = raw.trim();
    if (!text) continue;
    const comma = text.indexOf(",");
    if (comma < 0) return { error: { key: "code.error.point", params: { point: text } } };
    const lat = Number(text.slice(0, comma).trim());
    const lon = Number(text.slice(comma + 1).trim());
    if (!Number.isFinite(lat) || !Number.isFinite(lon)) {
      return { error: { key: "code.error.point", params: { point: text } } };
    }
    if (Math.abs(lat) > 90 || Math.abs(lon) > 180) {
      return { error: { key: "code.error.range", params: { lat, lon } } };
    }
    out.push([lat, lon]);
  }
  return { value: out };
}

function parseBox(payload: string):
  | { value: [number, number, number, number] }
  | { error: CodeError } {
  const parts = payload.split(",").map((part) => part.trim());
  if (parts.length !== 4) {
    return { error: { key: "code.error.box", params: { box: payload } } };
  }
  const numbers = parts.map(Number);
  if (numbers.some((value) => !Number.isFinite(value))) {
    return { error: { key: "code.error.box", params: { box: payload } } };
  }
  const [minLat, minLon, maxLat, maxLon] = numbers;
  if (
    Math.abs(minLat) > 90 ||
    Math.abs(maxLat) > 90 ||
    Math.abs(minLon) > 180 ||
    Math.abs(maxLon) > 180
  ) {
    return { error: { key: "code.error.range", params: { lat: minLat, lon: minLon } } };
  }
  if (minLat >= maxLat || minLon >= maxLon) {
    return { error: { key: "code.error.emptyBox", params: {} } };
  }
  return { value: [minLat, minLon, maxLat, maxLon] };
}

function splitOnce(text: string, separator: string): [string, string] {
  const at = text.indexOf(separator);
  if (at < 0) return [text, ""];
  return [text.slice(0, at), text.slice(at + separator.length)];
}

function percentEncode(text: string): string {
  let out = "";
  for (const byte of new TextEncoder().encode(text)) {
    const ch = String.fromCharCode(byte);
    if (/[A-Za-z0-9\-._~]/.test(ch)) {
      out += ch;
    } else {
      out += `%${byte.toString(16).toUpperCase().padStart(2, "0")}`;
    }
  }
  return out;
}

function percentDecode(text: string): string {
  const bytes: number[] = [];
  for (let i = 0; i < text.length; i += 1) {
    const ch = text[i];
    if (ch === "%" && i + 2 < text.length) {
      const hex = text.slice(i + 1, i + 3);
      const value = Number.parseInt(hex, 16);
      if (Number.isFinite(value)) {
        bytes.push(value);
        i += 2;
        continue;
      }
    }
    if (ch === "+") {
      bytes.push(32);
      continue;
    }
    bytes.push(...new TextEncoder().encode(ch));
  }
  return new TextDecoder().decode(new Uint8Array(bytes));
}
