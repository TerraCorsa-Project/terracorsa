// SPDX-License-Identifier: AGPL-3.0-or-later

// Los filtros del buscador de tramos y la ficha de cada candidato. Todo lo que se puede probar
// sin mapa ni DOM vive aquí: el cuerpo de la petición, las etiquetas y el texto de la ficha.

import { currentLang, t } from "./i18n";
import { encodeRouteCode } from "./routeCode";
import type { BBox, RouteStyle } from "./types";

export type StageSurface = "asphalt" | "dirt" | "mixed";
export type StageCorners = "fast" | "medium" | "twisty";
export type StageRelief = "flat" | "medium" | "mountain";
export type StageVillages = "avoid" | "allow";

/** Filtros elegidos en el panel. `null` es «cualquiera» y no se manda. */
export interface StageSearchParams {
  surface: StageSurface | null;
  kmMin: number | null;
  kmMax: number | null;
  corners: StageCorners | null;
  relief: StageRelief | null;
  villages: StageVillages | null;
}

/** Un tramo tal y como lo devuelve `/api/stage-search`. */
export interface StageCandidate {
  id: number;
  length_m: number;
  asphalt_pct: number;
  dirt_pct: number;
  curves_per_km: number;
  ascent_m: number;
  descent_m: number;
  max_slope_pct: number;
  villages: number;
  mean_width_m: number;
  score: number;
  waypoints: [number, number][];
  polyline: [number, number][];
  road_names: string[];
}

export interface StageSearchResponse {
  candidates: StageCandidate[];
  bbox: BBox;
  elapsed_ms: number;
  warnings: string[];
}

export interface StageSearchBody {
  bbox: BBox;
  online: boolean;
  max_results: number;
  surface?: StageSurface;
  km_min?: number;
  km_max?: number;
  corners?: StageCorners;
  relief?: StageRelief;
  villages?: StageVillages;
}

export function emptyStageParams(): StageSearchParams {
  return {
    surface: null,
    kmMin: null,
    kmMax: null,
    corners: null,
    relief: null,
    villages: null,
  };
}

/** Cuerpo de `POST /api/stage-search`: solo lleva los filtros que el usuario ha puesto. */
export function stageSearchRequestBody(
  params: StageSearchParams,
  bbox: BBox,
  online: boolean,
  maxResults = 5
): StageSearchBody {
  const body: StageSearchBody = { bbox: [...bbox] as BBox, online, max_results: maxResults };
  if (params.surface) body.surface = params.surface;
  if (params.kmMin !== null) body.km_min = params.kmMin;
  if (params.kmMax !== null) body.km_max = params.kmMax;
  if (params.corners) body.corners = params.corners;
  if (params.relief) body.relief = params.relief;
  if (params.villages) body.villages = params.villages;
  return body;
}

function decimal(value: number, digits: number): string {
  return new Intl.NumberFormat(currentLang() === "es" ? "es-ES" : "en-GB", {
    maximumFractionDigits: digits,
    minimumFractionDigits: 0,
  }).format(value);
}

/** Etiqueta de la longitud pedida: rango, valor aproximado o cualquiera. */
export function stageLengthLabel(min: number | null, max: number | null): string {
  if (min === null || max === null) return t("stage.length.any");
  if (min === max) return t("stage.length.approx", { km: decimal(min, 1) });
  return t("stage.length.value", { min: decimal(min, 1), max: decimal(max, 1) });
}

/** Ficha de una línea del tramo: lo que se compara al elegir entre candidatos. */
export function formatStageFicha(candidate: StageCandidate): string {
  return t("stage.result.ficha", {
    km: decimal(candidate.length_m / 1000, 1),
    asphalt: decimal(candidate.asphalt_pct, 0),
    dirt: decimal(candidate.dirt_pct, 0),
    curves: decimal(candidate.curves_per_km, 1),
    ascent: decimal(candidate.ascent_m, 0),
    slope: decimal(candidate.max_slope_pct, 1),
    villages: decimal(candidate.villages, 0),
    width: decimal(candidate.mean_width_m, 1),
  });
}

/** Shareable `terracorsa:v1/tramo/…` code for a stage candidate. */
export function stageCandidateShareCode(
  candidate: StageCandidate,
  bbox: BBox,
  name?: string | null,
  profile?: string | null,
  style?: RouteStyle | null
): string | null {
  const points = candidate.waypoints.length >= 2 ? candidate.waypoints : candidate.polyline;
  const encoded = encodeRouteCode({
    mode: "rally",
    points,
    bbox,
    name,
    profile,
    style,
  });
  return encoded.code;
}
