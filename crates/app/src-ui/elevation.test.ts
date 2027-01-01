// SPDX-License-Identifier: AGPL-3.0-or-later

import { describe, expect, test } from "bun:test";

import { elevationFellBack, elevationNoticeMessage } from "./elevation";
import { setLang } from "./i18n";
import type { ElevationSummary } from "./types";

function relief(overrides: Partial<ElevationSummary> = {}): ElevationSummary {
  return {
    provider_id: "spain-ign",
    provider: "IGN España (MDT05 / PNOA / Catastro)",
    cell_size_m: 5,
    from_cache: false,
    tiles_total: 10,
    tiles_cached: 0,
    retries: 0,
    fallback: null,
    ...overrides,
  };
}

const globalFallback = relief({
  provider_id: "global-fallback",
  provider: "Global Fallback (AWS Terrain Tiles / Mapzen Terrarium)",
  cell_size_m: 70.2,
  tiles_total: 1,
  fallback: { failed_provider: "IGN", reason: "HTTP 400: Raster size out of range" },
});

describe("elevation notice", () => {
  test("says nothing when the preferred provider answered", () => {
    expect(elevationFellBack(relief())).toBe(false);
    expect(elevationNoticeMessage(relief())).toBe("");
    expect(elevationNoticeMessage(null)).toBe("");
  });

  test("names the provider that failed, the reason and the cell size, in Spanish", () => {
    setLang("es");
    expect(elevationFellBack(globalFallback)).toBe(true);
    expect(elevationNoticeMessage(globalFallback)).toBe(
      "Relieve de respaldo: el IGN no respondió (HTTP 400: Raster size out of range). Se usa el relieve global, con celdas de unos 70 m; las cumbres salen suavizadas."
    );
  });

  test("writes the same notice in English", () => {
    setLang("en");
    expect(elevationNoticeMessage(globalFallback)).toBe(
      "Backup relief: IGN did not answer (HTTP 400: Raster size out of range). The global relief is used instead, with cells of about 70 m; peaks come out smoothed."
    );
    setLang("es");
  });

  test("a fallback to another regional provider names that provider as the source", () => {
    setLang("es");
    const swiss = relief({
      provider_id: "ch-swisstopo",
      provider: "Swisstopo (swissALTI3D / SWISSIMAGE)",
      cell_size_m: 2,
      fallback: { failed_provider: "IGN Francia", reason: "sin respuesta" },
    });
    expect(elevationNoticeMessage(swiss)).toBe(
      "Relieve de respaldo: IGN Francia no respondió (sin respuesta). Se usa Swisstopo (swissALTI3D / SWISSIMAGE), con celdas de unos 2 m."
    );
  });
});
