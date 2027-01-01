// SPDX-License-Identifier: AGPL-3.0-or-later

// The estimate panel's honest breakdown: how much of the wait is local work and how much is a
// download, with the sources that still have to answer. Pure functions so the wording is tested.

import { currentLang, t } from "./i18n";
import type { EstimateReport, ProfileEstimate } from "./types";

/** Seconds as the panel shows them: one decimal under ten, whole seconds from there up. */
export function formatEstimateSeconds(seconds: number): string {
  const safe = Number.isFinite(seconds) && seconds > 0 ? seconds : 0;
  const value = safe >= 10 ? Math.round(safe) : Math.round(safe * 10) / 10;
  const formatter = new Intl.NumberFormat(currentLang() === "es" ? "es-ES" : "en-GB", {
    maximumFractionDigits: 1,
    minimumFractionDigits: 0,
  });
  return formatter.format(value);
}

/** Peak memory as the panel shows it: `850 MB`, `2,1 GB`. */
export function formatMemory(megabytes: number): string {
  const safe = Number.isFinite(megabytes) && megabytes > 0 ? megabytes : 0;
  if (safe < 1000) {
    return `${Math.round(safe)} MB`;
  }
  const formatter = new Intl.NumberFormat(currentLang() === "es" ? "es-ES" : "en-GB", {
    maximumFractionDigits: 1,
  });
  return `${formatter.format(safe / 1024)} GB`;
}

/** Warning when the build is not going to fit in the memory that is free, `null` when it does. */
export function memoryWarning(neededMb: number, availableMb?: number): string | null {
  if (availableMb === undefined || neededMb <= availableMb * 0.9) {
    return null;
  }
  const gigabytes = (value: number) => formatMemory(Math.max(value, 1024)).replace(" GB", "");
  return t("estimate.ram.tight", { free: gigabytes(availableMb), need: gigabytes(neededMb) });
}

/** Sources that still have to come from the network, e.g. `Overpass 30 s · IGN PNOA 17 s (8 teselas)`. */
export function pendingNetworkSources(
  report: EstimateReport,
  profile?: ProfileEstimate
): string {
  const coverage = report.local.ortho_tiles[profile?.cli_name ?? "medium"];
  const landscape = report.local.landscape_photo_tiles?.[profile?.cli_name ?? "medium"];
  const missingTiles =
    Math.max(0, (coverage?.total ?? 0) - (coverage?.cached ?? 0)) +
    Math.max(0, (landscape?.total ?? 0) - (landscape?.cached ?? 0));
  const elevation = report.local.elevation_tiles;
  const ringRelief = report.local.landscape_relief_tiles;
  const missingDem =
    Math.max(0, (elevation?.total ?? 0) - (elevation?.cached ?? 0)) +
    Math.max(0, (ringRelief?.total ?? 0) - (ringRelief?.cached ?? 0));
  return (profile?.network ?? report.network)
    .filter((source) => source.estimated_secs > 0)
    .map((source) => {
      let tiles = "";
      if (source.key === "ortho_ign" && missingTiles > 0) {
        tiles = ` (${t("estimate.ortho.tiles", { n: missingTiles })})`;
      } else if (source.key === "elevation_ign" && missingDem > 0) {
        tiles = ` (${t("estimate.elevation.tiles", { n: missingDem })})`;
      }
      return `${source.label} ${formatEstimateSeconds(source.estimated_secs)} s${tiles}`;
    })
    .join(" · ");
}

/** One line for the panel: local work plus the downloads still ahead. */
export function estimateBreakdown(
  report: EstimateReport,
  profile: ProfileEstimate | undefined
): string {
  const calc = formatEstimateSeconds(
    profile?.estimated_calc_secs ?? report.estimated_calc_secs
  );
  const network = profile?.estimated_network_secs ?? report.estimated_network_secs;
  if (network <= 0) {
    return t("estimate.breakdown.local", { calc });
  }
  const sources = pendingNetworkSources(report, profile);
  return sources
    ? t("estimate.breakdown", {
        calc,
        network: formatEstimateSeconds(network),
        sources,
      })
    : t("estimate.breakdown.download", { calc, network: formatEstimateSeconds(network) });
}

/** Name of the region the user could download, when nothing covers the box. */
export function suggestedRegionName(report: EstimateReport): string | null {
  if (report.local.regions_covering.length > 0) return null;
  return report.region_suggestion?.name ?? null;
}
