// SPDX-License-Identifier: AGPL-3.0-or-later

// Road labels in the log: the road graph names a way after its OSM `name`, its `ref` or, when it
// has neither, the debug form of its kind ("Motorway"). The last case must read in the interface
// language instead of leaving an English enum name in the log.

import { t, type TextKey } from "./i18n";

const KIND_KEYS: Record<string, TextKey> = {
  Motorway: "road.kind.motorway",
  Primary: "road.kind.primary",
  Secondary: "road.kind.secondary",
  Tertiary: "road.kind.tertiary",
  Residential: "road.kind.residential",
  Unclassified: "road.kind.unclassified",
  Track: "road.kind.track",
  Raceway: "road.kind.raceway",
  Footway: "road.kind.footway",
};

/** Shows a road name as-is, and translates a bare highway-kind label. */
export function localizedRoadLabel(label: string): string {
  const clean = label.trim();
  const key = KIND_KEYS[clean];
  return key ? t(key) : clean;
}
