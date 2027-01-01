// SPDX-License-Identifier: AGPL-3.0-or-later

import { describe, expect, test } from "bun:test";

import { setLang } from "./i18n";
import { parseRouteCode } from "./routeCode";
import {
  emptyStageParams,
  formatStageFicha,
  stageCandidateShareCode,
  stageLengthLabel,
  stageSearchRequestBody,
} from "./stageSearch";
import type { StageCandidate } from "./stageSearch";
import type { BBox } from "./types";

const BBOX: BBox = [40.16, -5.62, 40.20, -5.40];

const CANDIDATE: StageCandidate = {
  id: 2,
  length_m: 8123.0,
  asphalt_pct: 74.0,
  dirt_pct: 26.0,
  curves_per_km: 11.4,
  ascent_m: 210.0,
  descent_m: 198.0,
  max_slope_pct: 9.4,
  villages: 1,
  mean_width_m: 5.8,
  score: 92.3,
  waypoints: [
    [40.17, -5.55],
    [40.18, -5.50],
  ],
  polyline: [
    [40.17, -5.55],
    [40.18, -5.50],
  ],
  road_names: ["Vía de prueba"],
};

describe("la petición de tramos", () => {
  test("sin filtros no manda ningún parámetro de filtro", () => {
    const body = stageSearchRequestBody(emptyStageParams(), BBOX, false);
    expect(body).toEqual({
      bbox: BBOX,
      online: false,
      max_results: 5,
    });
  });

  test("manda solo los filtros elegidos, con la longitud en kilómetros", () => {
    const body = stageSearchRequestBody(
      {
        surface: "dirt",
        kmMin: 6,
        kmMax: 10,
        corners: "twisty",
        relief: null,
        villages: "avoid",
      },
      BBOX,
      true
    );
    expect(body).toEqual({
      bbox: BBOX,
      online: true,
      max_results: 5,
      surface: "dirt",
      km_min: 6,
      km_max: 10,
      corners: "twisty",
      villages: "avoid",
    });
  });

  test("una longitud aproximada manda el mismo mínimo y máximo", () => {
    const body = stageSearchRequestBody(
      { ...emptyStageParams(), kmMin: 8, kmMax: 8 },
      BBOX,
      false
    );
    expect(body.km_min).toBe(8);
    expect(body.km_max).toBe(8);
  });
});

describe("la ficha del tramo", () => {
  test("en español dice longitud, firme, curvas, desnivel, travesías y ancho", () => {
    setLang("es");
    const ficha = formatStageFicha(CANDIDATE);
    expect(ficha).toContain("8,1 km");
    expect(ficha).toContain("74 % asfalto");
    expect(ficha).toContain("26 % tierra");
    expect(ficha).toContain("11,4 curvas/km");
    expect(ficha).toContain("subida 210 m");
    expect(ficha).toContain("pendiente máx. 9,4 %");
    expect(ficha).toContain("1 travesías");
    expect(ficha).toContain("ancho 5,8 m");
  });

  test("en inglés usa el punto decimal y sus propias palabras", () => {
    setLang("en");
    const ficha = formatStageFicha(CANDIDATE);
    expect(ficha).toContain("8.1 km");
    expect(ficha).toContain("74 % asphalt");
    expect(ficha).toContain("corners/km");
    expect(ficha).toContain("max slope 9.4%");
    expect(ficha).toContain("village crossings");
    setLang("es");
  });

  test("la etiqueta de longitud distingue rango, valor único y cualquiera", () => {
    setLang("es");
    expect(stageLengthLabel(null, null)).toBe("Cualquiera");
    expect(stageLengthLabel(8, 8)).toBe("≈8 km");
    expect(stageLengthLabel(6, 10)).toBe("6–10 km");
  });

  test("genera un código compartible terracorsa:v1/tramo válido para el candidato", () => {
    const code = stageCandidateShareCode(CANDIDATE, BBOX, "Tramo sierra", "fast", "auto");
    expect(typeof code).toBe("string");
    if (!code) throw new Error("expected share code");
    expect(code.startsWith("terracorsa:v1/tramo/")).toBe(true);
    const parsed = parseRouteCode(code);
    expect(parsed.error).toBeNull();
    expect(parsed.route?.mode).toBe("stage");
    expect(parsed.route?.points).toEqual(CANDIDATE.waypoints);
    expect(parsed.route?.name).toBe("Tramo sierra");
  });
});
