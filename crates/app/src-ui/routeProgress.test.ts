// SPDX-License-Identifier: AGPL-3.0-or-later

import { describe, expect, test } from "bun:test";

import {
  roadNameAtPosition,
  routeProgress,
  splineTotalMeters,
} from "./routeProgress";
import type { PreviewRoadLine, PreviewSplinePoint } from "./types";

function point(x: number, z: number, distance: number): PreviewSplinePoint {
  return {
    pos: [x, 0, z],
    dir: [1, 0, 0],
    normal: [0, 1, 0],
    width_left: 3,
    width_right: 3,
    distance,
    ideal_speed: 60,
  };
}

const ROUTE = [point(0, 0, 0), point(100, 0, 100), point(100, 100, 200), point(0, 100, 300)];

describe("progress along the whole track", () => {
  test("the total is the full route, not the street being driven", () => {
    expect(splineTotalMeters(ROUTE)).toBe(300);
  });

  test("a position halfway along the route reports half of the whole route", () => {
    const halfway = routeProgress(ROUTE, [100, 0, 50]);
    expect(halfway.distanceM).toBeCloseTo(150, 5);
    expect(halfway.totalM).toBe(300);
    expect(halfway.percent).toBeCloseTo(50, 5);
  });

  test("the last corner is near 100 %, not 100 % in the middle", () => {
    const nearEnd = routeProgress(ROUTE, [10, 0, 100]);
    expect(nearEnd.percent).toBeGreaterThan(90);
    expect(nearEnd.percent).toBeLessThan(100);
  });

  test("an empty route reports zero instead of dividing by zero", () => {
    expect(routeProgress([], [0, 0, 0])).toEqual({ distanceM: 0, totalM: 0, percent: 0 });
  });

  test("parallel leg 15 m away and a crossing never hijack local route progress", () => {
    // Outbound leg along z=0 (0 -> 400 m), turnaround, parallel return along z=15 (400 -> 100 m),
    // then crossing z=0 at x=100 southwards to z=-100.
    const loopRoute = [
      point(0, 0, 0),
      point(100, 0, 100),
      point(200, 0, 200),
      point(300, 0, 300),
      point(400, 0, 400),
      point(400, 15, 415),
      point(300, 15, 515),
      point(200, 15, 615),
      point(100, 15, 715),
      point(100, -100, 830),
    ];

    // Without a hint (old global nearest search), x=100..300 shifted 9 m toward z=15 jumps to ~515-715 m.
    expect(routeProgress(loopRoute, [100, 0, 9]).distanceM).toBeGreaterThan(500);

    // With local hint tracking from the previous frame, progress stays monotonic on the outbound leg.
    let hint = 0;
    let prevPct = -1;
    for (const x of [20, 60, 100, 140, 200, 260, 320, 380]) {
      const p = routeProgress(loopRoute, [x, 0, 9], hint);
      expect(p.distanceM).toBeCloseTo(x, 4);
      expect(p.percent).toBeGreaterThan(prevPct);
      expect(p.percent).toBeLessThan(50);
      prevPct = p.percent;
      hint = p.distanceM;
    }
  });

  test("roadNameAtPosition prefers the main route at junctions", () => {
    const roads: PreviewRoadLine[] = [
      {
        id: 1,
        name: "R-211",
        width_m: 7,
        is_main_route: true,
        points: [
          [0, 0, 0],
          [200, 0, 0],
        ],
      },
      {
        id: 2,
        name: "C-210",
        width_m: 6,
        is_main_route: false,
        points: [
          [100, 0, -50],
          [100, 0, 50],
        ],
      },
    ];
    // Slightly closer to the crossing road in X, but right on the main route corridor.
    expect(roadNameAtPosition(roads, [100, 0, 2], true)).toBe("R-211");
  });
});
