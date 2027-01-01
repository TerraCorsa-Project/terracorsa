// SPDX-License-Identifier: AGPL-3.0-or-later

import { describe, expect, test } from "bun:test";

import { classifySnapRouteFailure } from "./routeFailures";

describe("snap-route failures", () => {
  test("a missing region is reported as no_osm_data so the download dialog can open", () => {
    expect(
      classifySnapRouteFailure(409, { error: "no_osm_data", message: "No hay datos de OSM" })
    ).toEqual({ kind: "no_osm_data" });
  });

  test("any other failure keeps its message for the log", () => {
    expect(classifySnapRouteFailure(500, { error: "boom", message: "falló el motor" })).toEqual({
      kind: "error",
      message: "falló el motor",
    });
    expect(classifySnapRouteFailure(502, null)).toEqual({ kind: "error", message: "HTTP 502" });
  });

  test("a successful snap is not a failure", () => {
    expect(classifySnapRouteFailure(200, null)).toBeNull();
  });
});
