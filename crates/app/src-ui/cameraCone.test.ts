// SPDX-License-Identifier: AGPL-3.0-or-later

import { describe, expect, test } from "bun:test";
import {
  CONE_LENGTH_MAX_M,
  CONE_LENGTH_MIN_M,
  cameraCone,
  cameraConePose,
  cameraConeView,
  coneLengthM,
  conePolygon,
  coneViewKey,
  headingDegFromYaw,
  horizontalFovDeg,
  offsetLatLon,
  sceneToLatLon,
} from "./cameraCone";
import type { CameraConeFrame, CameraConeOrigin } from "./cameraCone";
import { CAMERA_MODES } from "./cameraModes";
import type { LatLon } from "./types";

// Neutral origin and 1:1 metre-per-degree scales, so the geometry is exact and the numbers below
// are the definition of the drawing instead of a measurement of it.
const ORIGIN: CameraConeOrigin = {
  originLat: 10,
  originLon: 20,
  metersPerDegLat: 111_000,
  metersPerDegLon: 111_000,
};

function frame(overrides: Partial<CameraConeFrame> = {}): CameraConeFrame {
  return {
    x: 0,
    z: 0,
    aerialYawRad: 0,
    streetYawRad: 0,
    streetHeightAboveGroundM: 1.7,
    orbitDistanceM: 650,
    fovDeg: 62,
    aspect: 16 / 9,
    ...overrides,
  };
}

function metresBetween(from: LatLon, to: LatLon): [number, number] {
  return [
    (to[0] - from[0]) * ORIGIN.metersPerDegLat,
    (to[1] - from[1]) * ORIGIN.metersPerDegLon,
  ];
}

describe("camera heading", () => {
  test("the viewer's yaw is a compass bearing: 0 looks north and -90 looks east", () => {
    expect(headingDegFromYaw(0)).toBe(0);
    expect(headingDegFromYaw(-Math.PI / 2)).toBeCloseTo(90, 9);
    expect(headingDegFromYaw(Math.PI / 2)).toBeCloseTo(270, 9);
    expect(headingDegFromYaw(Math.PI)).toBeCloseTo(180, 9);
  });

  test("a full turn wraps back into 0-360", () => {
    expect(headingDegFromYaw(-3 * Math.PI)).toBeCloseTo(180, 9);
    expect(headingDegFromYaw(0.25 * Math.PI)).toBeCloseTo(315, 9);
  });

  test("a broken yaw reads as north instead of NaN", () => {
    expect(headingDegFromYaw(Number.NaN)).toBe(0);
  });
});

describe("opening angle of the wedge", () => {
  test("a square canvas opens wider than the vertical field of view, a wide one much wider", () => {
    expect(horizontalFovDeg(60, 1)).toBeCloseTo(60, 6);
    const wide = horizontalFovDeg(60, 16 / 9);
    expect(wide).toBeGreaterThan(60);
    expect(wide).toBeLessThan(120);
    // tan(h/2) = aspect * tan(v/2), the definition of a horizontal field of view.
    const expected = (2 * Math.atan((16 / 9) * Math.tan((60 * Math.PI) / 360)) * 180) / Math.PI;
    expect(wide).toBeCloseTo(expected, 9);
  });

  test("a taller-than-wide canvas opens narrower", () => {
    expect(horizontalFovDeg(60, 0.5)).toBeLessThan(60);
  });

  test("a missing or absurd field of view falls back to a sane one", () => {
    expect(horizontalFovDeg(Number.NaN, 1)).toBeCloseTo(horizontalFovDeg(60, 1), 9);
    expect(horizontalFovDeg(0, 1)).toBeGreaterThan(0);
    expect(Number.isFinite(horizontalFovDeg(62, Number.NaN))).toBe(true);
  });
});

describe("reach of the wedge", () => {
  test("at street level it bottoms out at the minimum", () => {
    expect(coneLengthM(1.7)).toBe(CONE_LENGTH_MIN_M);
    expect(coneLengthM(0)).toBe(CONE_LENGTH_MIN_M);
    expect(coneLengthM(-5)).toBe(CONE_LENGTH_MIN_M);
  });

  test("it grows with the camera height and stops at the maximum", () => {
    expect(coneLengthM(120)).toBeGreaterThan(CONE_LENGTH_MIN_M);
    expect(coneLengthM(120)).toBeLessThan(CONE_LENGTH_MAX_M);
    expect(coneLengthM(2000)).toBe(CONE_LENGTH_MAX_M);
    expect(coneLengthM(Number.NaN)).toBe(CONE_LENGTH_MIN_M);
  });
});

describe("scene metres on the map", () => {
  test("the origin is the preview origin and -z goes north", () => {
    expect(sceneToLatLon(0, 0, ORIGIN)).toEqual([10, 20]);
    const north = sceneToLatLon(0, -1110, ORIGIN);
    expect(north[0]).toBeCloseTo(10.01, 9);
    expect(north[1]).toBeCloseTo(20, 9);
    const east = sceneToLatLon(1110, 0, ORIGIN);
    expect(east[0]).toBeCloseTo(10, 9);
    expect(east[1]).toBeCloseTo(20.01, 9);
  });

  test("walking a bearing lands where the compass says", () => {
    const north = offsetLatLon([10, 20], 0, 111, ORIGIN);
    expect(north[0]).toBeCloseTo(10.001, 9);
    expect(north[1]).toBeCloseTo(20, 9);
    const east = offsetLatLon([10, 20], 90, 111, ORIGIN);
    expect(east[0]).toBeCloseTo(10, 9);
    expect(east[1]).toBeCloseTo(20.001, 9);
    const west = offsetLatLon([10, 20], 270, 111, ORIGIN);
    expect(west[1]).toBeCloseTo(19.999, 9);
    const south = offsetLatLon([10, 20], 180, 111, ORIGIN);
    expect(south[0]).toBeCloseTo(9.999, 9);
  });
});

describe("pose of the active camera", () => {
  test("every enabled camera mode places the cone", () => {
    for (const mode of CAMERA_MODES) {
      const pose = cameraConePose(mode, frame());
      expect(Number.isFinite(pose.x)).toBe(true);
      expect(Number.isFinite(pose.yawRad)).toBe(true);
    }
  });

  test("the street mode uses the street heading, not the orbit's", () => {
    const f = frame({ aerialYawRad: 0, streetYawRad: -Math.PI / 2 });
    expect(headingDegFromYaw(cameraConePose("street", f).yawRad)).toBeCloseTo(90, 9);
    expect(headingDegFromYaw(cameraConePose("aerial", f).yawRad)).toBeCloseTo(0, 9);
  });

  test("reach follows the ground clearance at street level and the orbit distance above", () => {
    const f = frame({ streetHeightAboveGroundM: 40, orbitDistanceM: 700 });
    expect(cameraConePose("street", f).heightAboveGroundM).toBe(40);
    expect(cameraConePose("aerial", f).heightAboveGroundM).toBe(700);
  });
});

describe("the wedge polygon", () => {
  const view = cameraConeView(cameraConePose("street", frame()), ORIGIN)!;

  test("the camera sits at the apex and the arc is `lengthM` away", () => {
    const polygon = conePolygon(view, ORIGIN, 8);
    expect(polygon[0]).toEqual([view.lat, view.lon]);
    expect(polygon.length).toBe(10);
    for (const point of polygon.slice(1)) {
      const [north, east] = metresBetween(polygon[0], point);
      expect(Math.hypot(north, east)).toBeCloseTo(view.lengthM, 6);
    }
  });

  test("it opens `halfAngle` each side of the heading and stays closed", () => {
    const polygon = conePolygon(view, ORIGIN, 8);
    const heading = (view.headingDeg * Math.PI) / 180;
    const wanted = [heading - (view.halfAngleDeg * Math.PI) / 180, heading + (view.halfAngleDeg * Math.PI) / 180];
    const ends = [polygon[1], polygon[polygon.length - 1]];
    ends.forEach((end, i) => {
      const [north, east] = metresBetween(polygon[0], end);
      const bearing = Math.atan2(east, north);
      expect(Math.cos(bearing - wanted[i])).toBeCloseTo(1, 6);
      expect(Math.sin(bearing - wanted[i])).toBeCloseTo(0, 6);
    });
  });

  test("a heading east points the wedge east", () => {
    const east = cameraConeView(
      cameraConePose("street", frame({ streetYawRad: -Math.PI / 2 })),
      ORIGIN
    )!;
    const middle = conePolygon(east, ORIGIN, 2)[2];
    const [, eastM] = metresBetween([east.lat, east.lon], middle);
    expect(eastM).toBeGreaterThan(east.lengthM * 0.99);
  });

  test("the steps are clamped so a degenerate request still draws a triangle", () => {
    expect(conePolygon(view, ORIGIN, 0).length).toBe(4);
    expect(conePolygon(view, ORIGIN, Number.NaN).length).toBeGreaterThan(3);
  });
});

describe("what the map has to redraw", () => {
  test("an unchanged camera gives the same key, a moved one does not", () => {
    const a = cameraCone("street", frame(), ORIGIN)!;
    const b = cameraCone("street", frame(), ORIGIN)!;
    const moved = cameraCone("street", frame({ x: 30 }), ORIGIN)!;
    const turned = cameraCone("street", frame({ streetYawRad: -0.2 }), ORIGIN)!;
    expect(a.key).toBe(coneViewKey(b.view));
    expect(moved.key === a.key).toBe(false);
    expect(turned.key === a.key).toBe(false);
  });

  test("millimetres below the map's precision are not a redraw", () => {
    const a = cameraCone("street", frame(), ORIGIN)!;
    const nudged = cameraCone("street", frame({ x: 0.001 }), ORIGIN)!;
    expect(nudged.key).toBe(a.key);
  });

  test("no preview origin means nothing to draw", () => {
    const broken: CameraConeOrigin = { ...ORIGIN, metersPerDegLat: 0 };
    expect(cameraCone("street", frame(), broken)).toBeNull();
    expect(cameraConeView(cameraConePose("street", frame()), broken)).toBeNull();
    expect(
      cameraConeView(cameraConePose("aerial", frame({ x: Number.NaN })), ORIGIN)
    ).toBeNull();
  });

  test("both modes give a polygon the map can paint", () => {
    for (const mode of CAMERA_MODES) {
      const shape = cameraCone(mode, frame(), ORIGIN)!;
      expect(shape === null).toBe(false);
      expect(shape.polygon.length).toBeGreaterThan(3);
      expect(shape.polygon.every((p) => Number.isFinite(p[0]) && Number.isFinite(p[1]))).toBe(
        true
      );
      expect(shape.view.headingDeg).toBeGreaterThanOrEqual(0);
      expect(shape.view.headingDeg).toBeLessThan(360);
    }
  });
});
