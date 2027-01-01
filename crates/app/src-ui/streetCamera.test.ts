// SPDX-License-Identifier: AGPL-3.0-or-later

// The street camera is the ground-level half of the single 3D view: "Caer aquí" drops it at eye
// height and from there WASD walks, E/Q (space/ctrl) climbs and the ground under it is followed
// through a first-order filter so stepping from one ground mesh to the next never makes the
// height hop. Pure maths, no renderer, so every number can be pinned here.

import { describe, expect, test } from "bun:test";
import {
  AERIAL_HANDOVER_HEIGHT_M,
  CLIMB_SPEED_MPS,
  EYE_HEIGHT_M,
  MIN_HEIGHT_ABOVE_GROUND_M,
  cameraY,
  createStreetCamera,
  followGround,
  landCamera,
  reachedAerialHeight,
  stepStreetCamera,
} from "./streetCamera";
import {
  aerialReturnTarget,
  firstPersonQuaternion,
  writeOrbitCameraPose,
} from "./viewerInput";

const IDLE = { forward: 0, strafe: 0, rise: 0 };
const DT = 1 / 60;

describe("Caer aquí", () => {
  test("lands at eye height over the point, looking level where the aerial view looked", () => {
    const cam = landCamera(120, -40, 725.5, 1.2);
    expect(cam.x).toBe(120);
    expect(cam.z).toBe(-40);
    expect(cam.groundY).toBe(725.5);
    expect(cameraY(cam)).toBeCloseTo(725.5 + EYE_HEIGHT_M, 6);
    expect(cam.yaw).toBe(1.2);
    expect(cam.pitch).toBe(0);
    expect(EYE_HEIGHT_M).toBeGreaterThan(1.6);
    expect(EYE_HEIGHT_M).toBeLessThan(1.8);
  });
});

describe("walking and climbing at the same time", () => {
  test("rises without a single frame jump while the horizontal position advances", () => {
    const flat = () => 100;
    const cam = createStreetCamera(0, 0, 100, 0);
    let previousY = cameraY(cam);
    let maxStep = 0;
    for (let frame = 0; frame < 120; frame++) {
      stepStreetCamera(
        cam,
        { forward: 1, strafe: 0, rise: 1, speedMult: 2, sprint: false },
        DT,
        flat
      );
      const y = cameraY(cam);
      maxStep = Math.max(maxStep, Math.abs(y - previousY));
      previousY = y;
    }
    // Yaw 0 walks towards -Z.
    expect(cam.z).toBeLessThan(-40);
    expect(Math.abs(cam.x)).toBeLessThan(1e-6);
    const climbed = cam.heightAboveGround - EYE_HEIGHT_M;
    expect(climbed).toBeGreaterThan(8);
    expect(maxStep).toBeLessThanOrEqual(CLIMB_SPEED_MPS * DT + 1e-6);
    expect(maxStep).toBeGreaterThan(0.01);
  });

  test("the climb starts and stops gently instead of snapping the height", () => {
    const cam = createStreetCamera(0, 0, 0, 0);
    stepStreetCamera(cam, { ...IDLE, rise: 1 }, DT, () => 0);
    const firstStep = cameraY(cam) - EYE_HEIGHT_M;
    expect(firstStep).toBeLessThan(CLIMB_SPEED_MPS * DT * 0.5);

    for (let frame = 0; frame < 60; frame++) {
      stepStreetCamera(cam, { ...IDLE, rise: 1 }, DT, () => 0);
    }
    const rising = cameraY(cam);
    stepStreetCamera(cam, IDLE, DT, () => 0);
    const firstIdleStep = cameraY(cam) - rising;
    expect(firstIdleStep).toBeGreaterThan(0);
    expect(firstIdleStep).toBeLessThan(CLIMB_SPEED_MPS * DT);

    for (let frame = 0; frame < 180; frame++) {
      stepStreetCamera(cam, IDLE, DT, () => 0);
    }
    expect(cam.climbMps).toBeLessThan(1e-3);
  });

  test("climbing down never sinks through the ground", () => {
    const cam = createStreetCamera(0, 0, 50, 0);
    for (let frame = 0; frame < 240; frame++) {
      stepStreetCamera(cam, { ...IDLE, rise: -1 }, DT, () => 50);
    }
    expect(cam.heightAboveGround).toBeCloseTo(MIN_HEIGHT_ABOVE_GROUND_M, 6);
    expect(cameraY(cam)).toBeGreaterThanOrEqual(50);
  });

  test("the climb has no artificial ceiling and hands the view back to the orbit", () => {
    const cam = createStreetCamera(0, 0, 0, 0);
    let frames = 0;
    while (!reachedAerialHeight(cam) && frames < 60 * 120) {
      stepStreetCamera(cam, { ...IDLE, rise: 1 }, DT, () => 0);
      frames += 1;
    }
    expect(reachedAerialHeight(cam)).toBe(true);
    expect(AERIAL_HANDOVER_HEIGHT_M).toBeGreaterThan(100);
    expect(cam.heightAboveGround).toBeGreaterThanOrEqual(AERIAL_HANDOVER_HEIGHT_M);
    expect(cam.heightAboveGround).toBeLessThan(AERIAL_HANDOVER_HEIGHT_M + CLIMB_SPEED_MPS * DT + 1e-6);
  });
});

describe("ground height filter", () => {
  test("a 0.4 m step between two ground meshes never makes the camera hop", () => {
    // Two neighbouring ground meshes: 0 m for x < 0 and 0.4 m for x >= 0.
    const ground = (x: number) => (x < 0 ? 0 : 0.4);
    const cam = createStreetCamera(-5, 0, 0, -Math.PI / 2);
    let previousY = cameraY(cam);
    let maxJump = 0;
    for (let frame = 0; frame < 240; frame++) {
      stepStreetCamera(cam, { forward: 1, strafe: 0, rise: 0, speedMult: 0.5 }, DT, ground);
      const y = cameraY(cam);
      maxJump = Math.max(maxJump, Math.abs(y - previousY));
      previousY = y;
    }
    expect(cam.x).toBeGreaterThan(0.5);
    expect(maxJump).toBeLessThan(0.1);
    expect(maxJump).toBeGreaterThan(0.001);
    expect(cameraY(cam)).toBeCloseTo(0.4 + EYE_HEIGHT_M, 2);
  });

  test("a failed ground sample keeps the last height instead of falling to zero", () => {
    const cam = createStreetCamera(0, 0, 120, 0);
    for (let frame = 0; frame < 60; frame++) {
      stepStreetCamera(cam, { ...IDLE, forward: 1 }, DT, () => null);
    }
    expect(cam.groundY).toBe(120);
    stepStreetCamera(cam, IDLE, DT, () => Number.NaN);
    expect(cam.groundY).toBe(120);
    expect(cameraY(cam)).toBeCloseTo(120 + EYE_HEIGHT_M, 6);

    expect(followGround(50, null, DT)).toBe(50);
    expect(followGround(50, Number.NaN, DT)).toBe(50);
    expect(followGround(50, 50.4, DT)).toBeGreaterThan(50);
    expect(followGround(50, 50.4, DT)).toBeLessThan(50.4);
  });

  test("walking speed follows the camera-speed multiplier and the sprint", () => {
    const walk = createStreetCamera(0, 0, 0, 0);
    stepStreetCamera(walk, { forward: 1, strafe: 0, rise: 0, speedMult: 1 }, DT, () => 0);
    const slow = Math.abs(walk.z);

    const fast = createStreetCamera(0, 0, 0, 0);
    stepStreetCamera(
      fast,
      { forward: 1, strafe: 0, rise: 0, speedMult: 2, sprint: true },
      DT,
      () => 0
    );
    expect(Math.abs(fast.z)).toBeGreaterThan(slow * 4);
  });

  test("diagonal walking is not faster than walking straight", () => {
    const straight = createStreetCamera(0, 0, 0, 0);
    stepStreetCamera(straight, { forward: 1, strafe: 0, rise: 0, speedMult: 1 }, DT, () => 0);
    const diagonal = createStreetCamera(0, 0, 0, 0);
    stepStreetCamera(diagonal, { forward: 1, strafe: 1, rise: 0, speedMult: 1 }, DT, () => 0);
    const straightDist = Math.hypot(straight.x, straight.z);
    const diagonalDist = Math.hypot(diagonal.x, diagonal.z);
    expect(diagonalDist).toBeCloseTo(straightDist, 6);
  });
});

describe("the street camera and the aerial orbit are one camera", () => {
  test("landing, climbing to the handover and going back to the orbit never jumps", () => {
    const ground = (x: number) => 100 + Math.sin(x * 0.01) * 5;
    const cam = landCamera(0, 0, ground(0), 0.7);
    let previous = { x: cam.x, y: cameraY(cam), z: cam.z };
    let maxFrameStep = 0;
    let frames = 0;
    while (!reachedAerialHeight(cam) && frames < 60 * 120) {
      stepStreetCamera(
        cam,
        { forward: 1, strafe: 0, rise: 1, speedMult: 1, sprint: false },
        DT,
        ground
      );
      const y = cameraY(cam);
      maxFrameStep = Math.max(
        maxFrameStep,
        Math.hypot(cam.x - previous.x, y - previous.y, cam.z - previous.z)
      );
      previous = { x: cam.x, y, z: cam.z };
      frames += 1;
    }
    expect(reachedAerialHeight(cam)).toBe(true);
    // Walking at 22.5 m/s and climbing at 9 m/s with dt = 1/60 never moves the camera more
    // than ~0.4 m in one frame: no jumps anywhere in the climb.
    expect(maxFrameStep).toBeLessThan(0.5);

    // The orbit takes over at exactly the same spot and looking the same way.
    const pos = { x: cam.x, y: cameraY(cam), z: cam.z };
    const dist = 650;
    const target = aerialReturnTarget(pos, cam.yaw, cam.pitch, dist);
    const outPos = { x: 0, y: 0, z: 0 };
    const outQuat = { x: 0, y: 0, z: 0, w: 1 };
    writeOrbitCameraPose(target.x, target.y, target.z, cam.yaw, -cam.pitch, dist, outPos, outQuat);
    expect(Math.hypot(outPos.x - pos.x, outPos.y - pos.y, outPos.z - pos.z)).toBeLessThan(1e-6);
    const look = firstPersonQuaternion(cam.yaw, cam.pitch);
    expect(outQuat.x).toBeCloseTo(look[0], 6);
    expect(outQuat.y).toBeCloseTo(look[1], 6);
    expect(outQuat.z).toBeCloseTo(look[2], 6);
    expect(outQuat.w).toBeCloseTo(look[3], 6);
  });
});

describe("street camera smoothing, floor and building collision", () => {
  test("horizontal WASD starts and brakes gently instead of snapping", () => {
    const cam = createStreetCamera(0, 0, 0, 0);
    stepStreetCamera(cam, { forward: 1, strafe: 0, rise: 0, speedMult: 1 }, DT, () => 0);
    const firstStep = Math.abs(cam.z);
    expect(firstStep).toBeGreaterThan(0);
    expect(firstStep).toBeLessThan(0.15);

    for (let f = 0; f < 60; f++) {
      stepStreetCamera(cam, { forward: 1, strafe: 0, rise: 0, speedMult: 1 }, DT, () => 0);
    }
    const cruisingSpeed = Math.hypot(cam.vx, cam.vz);
    expect(cruisingSpeed).toBeGreaterThan(20);

    stepStreetCamera(cam, IDLE, DT, () => 0);
    const brakingSpeed = Math.hypot(cam.vx, cam.vz);
    expect(brakingSpeed).toBeGreaterThan(0);
    expect(brakingSpeed).toBeLessThan(cruisingSpeed);

    for (let f = 0; f < 90; f++) {
      stepStreetCamera(cam, IDLE, DT, () => 0);
    }
    expect(Math.hypot(cam.vx, cam.vz)).toBe(0);
  });

  test("walking over undulating synthetic terrain never drops below terrain + 1.5 m", () => {
    const terrain = (x: number, z: number) => 100 + Math.sin(x * 0.04) * 12 + Math.cos(z * 0.03) * 8;
    const cam = createStreetCamera(0, 0, terrain(0, 0), -Math.PI / 4);
    expect(MIN_HEIGHT_ABOVE_GROUND_M).toBeGreaterThanOrEqual(1.5);

    for (let f = 0; f < 240; f++) {
      stepStreetCamera(cam, { forward: 1, strafe: 0, rise: -1, speedMult: 1 }, DT, terrain);
      const ground = terrain(cam.x, cam.z);
      expect(cameraY(cam)).toBeGreaterThanOrEqual(ground + 1.0);
    }
    // After stopping on flat/descending input, settles at >= 1.5 m above ground.
    for (let f = 0; f < 60; f++) {
      stepStreetCamera(cam, { forward: 0, strafe: 0, rise: -1, speedMult: 1 }, DT, terrain);
    }
    expect(cameraY(cam)).toBeGreaterThanOrEqual(terrain(cam.x, cam.z) + 1.5 - 1e-3);
  });

  test("street camera cannot enter a building box and slides along its wall", () => {
    const house = { minX: -5, minY: 0, minZ: -20, maxX: 5, maxY: 8, maxZ: -10 };
    // Facing -Z with a slight rightward drift, walking straight into the south wall at z = -10.
    const cam = createStreetCamera(0, -6, 0, -0.2);
    for (let f = 0; f < 120; f++) {
      stepStreetCamera(
        cam,
        { forward: 1, strafe: 0, rise: 0, speedMult: 1 },
        DT,
        () => 0,
        [house]
      );
      expect(
        cam.x > house.minX - 0.79 &&
          cam.x < house.maxX + 0.79 &&
          cam.z > house.minZ - 0.79 &&
          cam.z < house.maxZ + 0.79
      ).toBe(false);
    }
    // Slid along the wall in +X rather than staying stuck in place.
    expect(cam.x).toBeGreaterThan(1.0);
  });
});
