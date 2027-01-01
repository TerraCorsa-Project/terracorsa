// SPDX-License-Identifier: AGPL-3.0-or-later

import { describe, expect, test } from "bun:test";

import { estimateBreakdown, formatEstimateSeconds, formatMemory, memoryWarning, pendingNetworkSources, suggestedRegionName } from "./estimate";
import { setLang } from "./i18n";
import type { EstimateReport, ProfileEstimate } from "./types";

function profile(calc: number, network: number): ProfileEstimate {
  return {
    cli_name: "medium",
    estimated_peak_ram_mb: 120,
    estimated_disk_mb: 8,
    estimated_calc_secs: calc,
    estimated_network_secs: network,
    estimated_time_secs: calc + network,
  };
}

function report(overrides: Partial<EstimateReport> = {}): EstimateReport {
  return {
    area_km2: 8.45,
    estimated_streets: 40,
    estimated_buildings: 120,
    profiles: [profile(3, 0)],
    local: {
      regions_covering: [],
      osm_cached: false,
      elevation_cached: false,
      ortho_tiles: { medium: { total: 4, cached: 0 } },
      ortho_uncovered: false,
    },
    network: [
      { key: "osm_overpass", label: "Overpass", available_locally: false, estimated_secs: 30 },
      { key: "elevation_ign", label: "IGN MDT", available_locally: false, estimated_secs: 12 },
      { key: "ortho_ign", label: "IGN PNOA", available_locally: false, estimated_secs: 38 },
    ],
    estimated_network_secs: 80,
    estimated_calc_secs: 3,
    ...overrides,
  };
}

describe("estimate breakdown", () => {
  test("splits local work from the download in Spanish", () => {
    setLang("es");
    const text = estimateBreakdown(report(), profile(3, 80));
    expect(text).toBe(
      "~3 s de cálculo + ~80 s de descarga (Overpass 30 s · IGN MDT 12 s · IGN PNOA 38 s (4 teselas))"
    );
  });

  test("says the data is already cached when nothing has to be downloaded", () => {
    setLang("es");
    const warm = report({
      local: {
        regions_covering: ["region-a"],
        osm_cached: true,
        elevation_cached: true,
        ortho_tiles: { medium: { total: 4, cached: 4 } },
        ortho_uncovered: false,
      },
      network: [
        { key: "osm_overpass", label: "Overpass", available_locally: true, estimated_secs: 0 },
        { key: "elevation_ign", label: "IGN MDT", available_locally: true, estimated_secs: 0 },
        { key: "ortho_ign", label: "IGN PNOA", available_locally: true, estimated_secs: 0 },
      ],
      estimated_network_secs: 0,
    });
    expect(estimateBreakdown(warm, profile(3, 0))).toBe(
      "~3 s de cálculo · los datos ya están en la caché"
    );
    expect(pendingNetworkSources(warm)).toBe("");
  });

  test("uses the selected profile's split", () => {
    setLang("es");
    const slow = profile(9, 80);
    expect(estimateBreakdown(report(), slow)).toContain("~9 s de cálculo");
  });

  test("writes the same split in English", () => {
    setLang("en");
    const text = estimateBreakdown(report(), profile(3, 80));
    expect(text).toBe(
      "~3 s of work + ~80 s of download (Overpass 30 s · IGN MDT 12 s · IGN PNOA 38 s (4 tiles))"
    );
    setLang("es");
  });

  test("counts only the photo tiles that are still missing", () => {
    setLang("es");
    const partly = report({
      local: {
        regions_covering: ["region-a"],
        osm_cached: true,
        elevation_cached: true,
        ortho_tiles: { medium: { total: 10, cached: 7 } },
        ortho_uncovered: false,
      },
    });
    expect(pendingNetworkSources(partly, profile(3, 20))).toContain("3 teselas");
  });

  test("counts the DEM tiles still missing, not the whole box", () => {
    setLang("es");
    const sixOfTen = report({
      local: {
        regions_covering: [],
        osm_cached: false,
        elevation_cached: false,
        elevation_tiles: { total: 10, cached: 6 },
        ortho_tiles: { medium: { total: 4, cached: 0 } },
        ortho_uncovered: false,
      },
    });
    expect(pendingNetworkSources(sixOfTen, profile(3, 80))).toContain("IGN MDT 12 s (4 teselas del MDT)");
    setLang("en");
    expect(pendingNetworkSources(sixOfTen, profile(3, 80))).toContain("(4 DEM tiles)");
    setLang("es");
  });

  test("counts the landscape photos and relief as tiles of the same download", () => {
    setLang("es");
    const withLandscape = report({
      network: [
        { key: "elevation_ign", label: "IGN MDT", available_locally: false, estimated_secs: 12 },
        { key: "ortho_ign", label: "IGN PNOA", available_locally: false, estimated_secs: 48 },
      ],
      local: {
        regions_covering: ["region-a"],
        osm_cached: true,
        elevation_cached: false,
        elevation_tiles: { total: 4, cached: 4 },
        landscape_relief_tiles: { total: 6, cached: 0 },
        ortho_tiles: { medium: { total: 10, cached: 10 } },
        landscape_photo_tiles: { medium: { total: 24, cached: 4 } },
        ortho_uncovered: false,
      },
    });
    const sources = pendingNetworkSources(withLandscape, profile(3, 96));
    expect(sources).toContain("IGN PNOA 48 s (20 teselas)");
    expect(sources).toContain("IGN MDT 12 s (6 teselas del MDT)");
  });

  test("uses the selected profile's own download, not the medium one", () => {
    setLang("es");
    const fast = { ...profile(5, 40), cli_name: "fast" as const };
    const withProfile = report({
      profiles: [fast],
      network: [
        { key: "ortho_ign", label: "IGN PNOA", available_locally: false, estimated_secs: 80 },
      ],
      local: {
        regions_covering: ["region-a"],
        osm_cached: true,
        elevation_cached: true,
        ortho_tiles: { medium: { total: 200, cached: 0 } },
        ortho_uncovered: false,
      },
    });
    fast.network = [
      { key: "ortho_ign", label: "IGN PNOA", available_locally: false, estimated_secs: 40 },
    ];
    const text = estimateBreakdown(withProfile, fast);
    expect(text).toContain("~40 s de descarga");
    expect(text.includes("~80 s")).toBe(false);
  });
});

describe("region suggestion", () => {
  test("names the region only when none is downloaded", () => {
    const withSuggestion = report({
      region_suggestion: { id: "region-a", name: "Region A", size_bytes: 1024 },
    });
    expect(suggestedRegionName(withSuggestion)).toBe("Region A");

    const downloaded = report({
      local: {
        ...withSuggestion.local,
        regions_covering: ["region-a"],
      },
      region_suggestion: { id: "region-a", name: "Region A", size_bytes: 1024 },
    });
    expect(suggestedRegionName(downloaded)).toBeNull();
  });

  test("without a suggestion it still says there is no region", () => {
    expect(suggestedRegionName(report())).toBeNull();
  });
});

describe("seconds in the panel", () => {
  test("keeps one decimal under ten and rounds above it", () => {
    setLang("es");
    expect(formatEstimateSeconds(3.04)).toBe("3");
    expect(formatEstimateSeconds(2.56)).toBe("2,6");
    expect(formatEstimateSeconds(80.4)).toBe("80");
  });
});

describe("memory in the panel", () => {
  test("speaks in gigabytes from one up", () => {
    setLang("es");
    expect(formatMemory(850.4)).toBe("850 MB");
    expect(formatMemory(2150)).toBe("2,1 GB");
  });

  test("warns only when the build does not fit", () => {
    setLang("es");
    expect(memoryWarning(2000, 8000)).toBeNull();
    expect(memoryWarning(2000)).toBeNull();
    expect(memoryWarning(5300, 4096)).toContain("Quedan 4 GB");
  });
});
