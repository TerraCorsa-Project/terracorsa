// SPDX-License-Identifier: AGPL-3.0-or-later

import { t } from "./i18n";
import type { SnapRouteUturn } from "./types";

/** Activity-log line for a deliberate U-turn and the waypoint that forces it. */
export function formatUturnLog(uturn: SnapRouteUturn): string {
  const [lat, lon] = uturn.position;
  return t("route.uturn.log", {
    point: uturn.waypoint_index + 1,
    lat: lat.toFixed(5),
    lon: lon.toFixed(5),
  });
}
