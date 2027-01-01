// SPDX-License-Identifier: AGPL-3.0-or-later

// The 3D view has a floor: the camera never goes under the terrain, and off the terrain the floor
// is the height of the nearest border point instead of a made-up minimum. Pure maths over a ground
// sampler, so every number can be pinned here.

import { describe, expect, test } from "bun:test";
import {
  groundFloorAt,
  nearestFootprintPoint,
  unionFootprint,
  type GroundFootprint,
} from "./groundFloor";
import {
  EYE_HEIGHT_M,
  MIN_HEIGHT_ABOVE_GROUND_M,
  cameraY,
  landCamera,
  stepStreetCamera,
} from "./streetCamera";
import {
  MIN_ORBIT_GROUND_CLEARANCE_M,
  clampOrbitPitchAboveGround,
  orbitGroundLift,
  writeOrbitCameraPose,
} from "./viewerInput";

const DT = 1 / 60;

const FOOTPRINT_EXAMPLE: GroundFootprint = { minX: -100, minZ: -200, maxX: 100, maxZ: 200 };

/** A slope that only exists inside the footprint: 40 m at the centre, rising towards +x. */
function slopeSample(footprint: GroundFootprint) {
  return (x: number, z: number): number | null => {
    const inside =
      x >= footprint.minX &&
      x <= footprint.maxX &&
      z >= footprint.minZ &&
      z <= footprint.maxZ;
    return inside ? 40 + x * 0.01 : null;
  };
}

describe("the floor of the terrain", () => {
  test("inside the terrain it is the height under the point", () => {
    const sample = slopeSample(FOOTPRINT_EXAMPLE);
    expect(groundFloorAt(50, 0, sample, FOOTPRINT_EXAMPLE, -999)).toBeCloseTo(40.5, 6);
  });

  test("outside it is the height of the nearest border point", () => {
    const sample = slopeSample(FOOTPRINT_EXAMPLE);
    // Far to the east of the map: the nearest border is x = maxX at this z.
    expect(groundFloorAt(5_000, 0, sample, FOOTPRINT_EXAMPLE, -999)).toBeCloseTo(
      40 + FOOTPRINT_EXAMPLE.maxX * 0.01,
      6
    );
    // Diagonally off the corner, both axes clamp to the nearest edge.
    expect(
      groundFloorAt(5_000, -5_000, sample, FOOTPRINT_EXAMPLE, -999)
    ).toBeCloseTo(40 + FOOTPRINT_EXAMPLE.maxX * 0.01, 6);
  });

  test("without ground even at the border it keeps the last known height", () => {
    const nothing = () => null;
    expect(groundFloorAt(0, 0, nothing, FOOTPRINT_EXAMPLE, 725)).toBe(725);
    expect(groundFloorAt(0, 0, nothing, null, 725)).toBe(725);
  });

  test("nearest border point clamps each axis and nothing else", () => {
    expect(nearestFootprintPoint(0, 0, FOOTPRINT_EXAMPLE)).toEqual([0, 0]);
    expect(nearestFootprintPoint(400, -900, FOOTPRINT_EXAMPLE)).toEqual([
      FOOTPRINT_EXAMPLE.maxX,
      FOOTPRINT_EXAMPLE.minZ,
    ]);
    expect(nearestFootprintPoint(0, 0, null)).toBeNull();
  });

  test("the extent of the scene covers every ground mesh and ignores broken boxes", () => {
    const union = unionFootprint([
      { minX: -100, minZ: -200, maxX: 100, maxZ: 0 },
      { minX: 0, minZ: 0, maxX: 300, maxZ: 250 },
      { minX: Number.NaN, minZ: 0, maxX: 1, maxZ: 1 },
    ]);
    expect(union).toEqual({ minX: -100, minZ: -200, maxX: 300, maxZ: 250 });
    expect(unionFootprint([])).toBeNull();
  });
});

describe("the orbital camera never goes under the terrain", () => {
  test("pushed down under the valley floor it stops at the minimum clearance", () => {
    const groundY = 120;
    const dist = 300;
    const yaw = 0.7;
    // The pan left the target 500 m under the floor: at that distance no pitch alone can keep the
    // camera out, because the clamp bottoms out at a right angle.
    const targetY = -500;
    const pitch = clampOrbitPitchAboveGround(
      targetY,
      -1.35,
      dist,
      groundY,
      MIN_ORBIT_GROUND_CLEARANCE_M
    );
    const pos = { x: 0, y: 0, z: 0 };
    const quat = { x: 0, y: 0, z: 0, w: 1 };
    writeOrbitCameraPose(0, targetY, 0, yaw, pitch, dist, pos, quat);
    expect(pos.y).toBeLessThan(groundY);

    const lift = orbitGroundLift(
      targetY,
      pitch,
      dist,
      groundY,
      MIN_ORBIT_GROUND_CLEARANCE_M
    );
    writeOrbitCameraPose(0, targetY + lift, 0, yaw, pitch, dist, pos, quat);
    expect(pos.y).toBeCloseTo(groundY + MIN_ORBIT_GROUND_CLEARANCE_M, 6);
  });

  test("an orbit already above the ground is left exactly where it is", () => {
    expect(orbitGroundLift(500, 0.4, 300, 120, MIN_ORBIT_GROUND_CLEARANCE_M)).toBe(0);
  });
});

describe("Caer aquí never lands under the map", () => {
  test("off the terrain it lands on the nearest border and cannot sink below the floor", () => {
    const sample = slopeSample(FOOTPRINT_EXAMPLE);
    const floor = (x: number, z: number) =>
      groundFloorAt(x, z, sample, FOOTPRINT_EXAMPLE, 0);
    const ground = floor(6_000, 0);
    expect(ground).toBeCloseTo(40 + FOOTPRINT_EXAMPLE.maxX * 0.01, 6);

    const cam = landCamera(6_000, 0, ground, 0);
    expect(cameraY(cam)).toBeCloseTo(ground + EYE_HEIGHT_M, 6);

    for (let frame = 0; frame < 240; frame++) {
      stepStreetCamera(cam, { forward: 0, strafe: 0, rise: -1 }, DT, floor);
    }
    expect(cameraY(cam)).toBeCloseTo(ground + MIN_HEIGHT_ABOVE_GROUND_M, 3);
    expect(MIN_HEIGHT_ABOVE_GROUND_M).toBeGreaterThanOrEqual(0.5);
  });
});
