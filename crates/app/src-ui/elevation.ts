// SPDX-License-Identifier: AGPL-3.0-or-later

// What the preview says when the relief did not come from the provider that should have served
// it (the IGN MDT05): a coarser global grid is used, and the user has to see it. The notice shares
// the warning banner of the aerial photo (see ortho.ts). Pure functions, so the wording is tested.

import { t } from "./i18n";
import type { ElevationSummary } from "./types";

/** True when a better provider failed and the relief in the scene is a fallback. */
export function elevationFellBack(elevation: ElevationSummary | null | undefined): boolean {
  return Boolean(elevation?.fallback);
}

/**
 * The sentence for the banner: which provider did not answer, why, and what is used instead with
 * which cell size. Empty when the preferred provider answered.
 */
export function elevationNoticeMessage(elevation: ElevationSummary | null | undefined): string {
  const fallback = elevation?.fallback;
  if (!elevation || !fallback) return "";
  const cell = Math.round(elevation.cell_size_m);
  if (elevation.provider_id === "global-fallback") {
    return t("elevation.fallback.global", {
      provider: fallback.failed_provider,
      reason: fallback.reason,
      cell,
    });
  }
  return t("elevation.fallback.other", {
    provider: fallback.failed_provider,
    reason: fallback.reason,
    source: elevation.provider,
    cell,
  });
}
