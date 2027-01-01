// SPDX-License-Identifier: AGPL-3.0-or-later

// What to tell the user when "Trazar ruta A-B" could not follow roads: a missing offline region
// (show the download dialog) is different from any other failure (log it).

export type SnapRouteFailure =
  | { kind: "no_osm_data" }
  | { kind: "error"; message: string };

/** Reads a `/api/snap-route` failure. `null` means the response is not a failure. */
export function classifySnapRouteFailure(
  status: number,
  body: { error?: string; message?: string } | null
): SnapRouteFailure | null {
  if (status >= 200 && status < 300) return null;
  if (body?.error === "no_osm_data") return { kind: "no_osm_data" };
  const message = body?.message?.trim();
  return {
    kind: "error",
    message: message && message.length > 0 ? message : `HTTP ${status}`,
  };
}
