// SPDX-License-Identifier: AGPL-3.0-or-later

// What each mouse gesture means in the 3D view. The mapping follows Google Earth: dragging with
// the left button orbits, dragging with the right or the middle button pans, the wheel zooms and a
// stationary right click opens the menu. Kept free of the DOM so the table can be tested.

import { describe, expect, test } from "bun:test";
import {
  AERIAL_SPRINT_FACTOR,
  DEFAULT_FOV_DEG,
  DEFAULT_LOOK_SENSITIVITY,
  DEFAULT_ORBIT_SENSITIVITY,
  MAX_DISTANCE_M,
  MAX_FOV_DEG,
  MAX_PITCH_RAD,
  MIN_DISTANCE_M,
  MIN_FOV_DEG,
  MIN_ORBIT_GROUND_CLEARANCE_M,
  aerialReturnTarget,
  applyFirstPersonLookDrag,
  applyOrbitLookDrag,
  clampOrbitPitchAboveGround,
  dampLookAngles,
  doubleClickActionFor,
  dragActionFor,
  escapeAction,
  extractBuildingBoxes,
  firstPersonQuaternion,
  fovScaledSensitivity,
  isGroundMaterial,
  isInsideBuildingBox,
  orbitCameraPose,
  orbitGroundLift,
  resolveBuildingCollision,
  shapeMouseDelta,
  stepAerialFly,
  wheelActionFor,
  writeOrbitCameraPose,
  zoomTargetTowardPoint,
  zoomedDistance,
  zoomedFov,
} from "./viewerInput";

describe("drag mapping", () => {
  test("the left button orbits and the right or middle button pans", () => {
    expect(dragActionFor(0, "aerial")).toBe("orbit");
    expect(dragActionFor(2, "aerial")).toBe("pan");
    expect(dragActionFor(1, "aerial")).toBe("pan");
  });

  test("at street level dragging looks around", () => {
    expect(dragActionFor(0, "street")).toBe("look");
    expect(dragActionFor(2, "street")).toBe("look");
  });

  test("the extra mouse buttons do nothing", () => {
    expect(dragActionFor(3, "aerial")).toBe("none");
    expect(dragActionFor(4, "street")).toBe("none");
  });
});

describe("wheel mapping", () => {
  test("the wheel zooms the aerial view and changes the field of view at street level", () => {
    expect(wheelActionFor("aerial")).toBe("distance");
    expect(wheelActionFor("street")).toBe("fov");
  });

  test("scrolling up comes closer and scrolling down backs off", () => {
    expect(zoomedDistance(1000, -120)).toBeLessThan(1000);
    expect(zoomedDistance(1000, 120)).toBeGreaterThan(1000);
    expect(zoomedFov(DEFAULT_FOV_DEG, -120)).toBeLessThan(DEFAULT_FOV_DEG);
    expect(zoomedFov(DEFAULT_FOV_DEG, 120)).toBeGreaterThan(DEFAULT_FOV_DEG);
  });

  test("the zoom scales proportionally to distance and field of view and keeps sane limits", () => {
    expect(zoomedDistance(MIN_DISTANCE_M, -100000)).toBe(MIN_DISTANCE_M);
    expect(zoomedDistance(MAX_DISTANCE_M, 100000)).toBe(MAX_DISTANCE_M);
    expect(zoomedFov(MIN_FOV_DEG, -100000)).toBe(MIN_FOV_DEG);
    expect(zoomedFov(MAX_FOV_DEG, 100000)).toBe(MAX_FOV_DEG);
    expect(Number.isFinite(zoomedDistance(Number.NaN, 10))).toBe(true);
    expect(Number.isFinite(zoomedFov(Number.NaN, 10))).toBe(true);

    const nearStep = Math.abs(zoomedDistance(100, -120) - 100);
    const farStep = Math.abs(zoomedDistance(2000, -120) - 2000);
    expect(farStep).toBeCloseTo(nearStep * 20, 4);
  });

  test("zooming toward a cursor point keeps yaw and pitch unchanged", () => {
    const startTarget = { x: 0, y: 10, z: 0 };
    const cursor = { x: 120, y: 20, z: -80 };
    const yaw = 0.7;
    const pitch = 0.45;
    const prevDist = 500;
    const nextDist = zoomedDistance(prevDist, -120);
    const nextTarget = zoomTargetTowardPoint(startTarget, cursor, prevDist, nextDist);

    const before = orbitCameraPose([startTarget.x, startTarget.y, startTarget.z], yaw, pitch, prevDist);
    const after = orbitCameraPose([nextTarget.x, nextTarget.y, nextTarget.z], yaw, pitch, nextDist);

    expect(after.quat[0]).toBeCloseTo(before.quat[0], 8);
    expect(after.quat[1]).toBeCloseTo(before.quat[1], 8);
    expect(after.quat[2]).toBeCloseTo(before.quat[2], 8);
    expect(after.quat[3]).toBeCloseTo(before.quat[3], 8);
    // Camera moved closer to the cursor point along the exact ray from cursor to initial camera.
    const dBefore = Math.hypot(before.pos[0] - cursor.x, before.pos[1] - cursor.y, before.pos[2] - cursor.z);
    const dAfter = Math.hypot(after.pos[0] - cursor.x, after.pos[1] - cursor.y, after.pos[2] - cursor.z);
    expect(dAfter / dBefore).toBeCloseTo(nextDist / prevDist, 6);
  });
});

describe("double click", () => {
  test("the aerial view flies to the point instead of dropping the camera in the street", () => {
    expect(doubleClickActionFor("aerial")).toBe("zoom-to-point");
  });

  test("at street level a double click does nothing", () => {
    expect(doubleClickActionFor("street")).toBe("none");
  });
});

describe("escape", () => {
  test("closes an open menu first", () => {
    expect(escapeAction({ menuOpen: true, camMode: "street" })).toBe("close-menus");
    expect(escapeAction({ menuOpen: true, camMode: "aerial" })).toBe("close-menus");
  });

  test("at street level it goes back to the aerial orbit", () => {
    expect(escapeAction({ menuOpen: false, camMode: "street" })).toBe("back-to-aerial");
  });

  test("in the aerial view it leaves the camera alone", () => {
    expect(escapeAction({ menuOpen: false, camMode: "aerial" })).toBe("none");
  });
});

function rotateByQuat(
  v: readonly [number, number, number],
  q: readonly [number, number, number, number]
): [number, number, number] {
  const [qx, qy, qz, qw] = q;
  const [vx, vy, vz] = v;
  const ix = qw * vx + qy * vz - qz * vy;
  const iy = qw * vy + qz * vx - qx * vz;
  const iz = qw * vz + qx * vy - qy * vx;
  const iw = -qx * vx - qy * vy - qz * vz;
  return [
    ix * qw + iw * -qx + iy * -qz - iz * -qy,
    iy * qw + iw * -qy + iz * -qx - ix * -qz,
    iz * qw + iw * -qz + ix * -qy - iy * -qx,
  ];
}

describe("comfortable look, sensitivity scaling, pitch clamp and zero roll", () => {
  test("dragging down pitches upward with smooth non-linear acceleration and soft defaults", () => {
    expect(DEFAULT_LOOK_SENSITIVITY).toBeLessThan(0.002);
    expect(DEFAULT_ORBIT_SENSITIVITY).toBeLessThan(0.003);

    const start = { yaw: 0, pitch: 0 };
    const small = applyFirstPersonLookDrag(start, 0, 2, DEFAULT_LOOK_SENSITIVITY, 1);
    const large = applyFirstPersonLookDrag(start, 0, 40, DEFAULT_LOOK_SENSITIVITY, 1);
    expect(small.pitch).toBeGreaterThan(0);
    // Non-linear acceleration: small micro-drags have lower per-pixel gain than broad sweeps.
    expect(small.pitch / 2).toBeLessThan(large.pitch / 40);
    expect(shapeMouseDelta(-10)).toBeCloseTo(-shapeMouseDelta(10), 6);

    const draggedRight = applyFirstPersonLookDrag(start, 40, 0, DEFAULT_LOOK_SENSITIVITY, 1);
    expect(Math.abs(draggedRight.yaw)).toBeCloseTo(Math.abs(large.pitch), 6);
  });

  test("sensitivity scales proportionally with the field of view", () => {
    const base = DEFAULT_LOOK_SENSITIVITY;
    const atDefault = fovScaledSensitivity(base, DEFAULT_FOV_DEG, DEFAULT_FOV_DEG);
    const atHalf = fovScaledSensitivity(base, DEFAULT_FOV_DEG * 0.5, DEFAULT_FOV_DEG);
    const atMin = fovScaledSensitivity(base, MIN_FOV_DEG, DEFAULT_FOV_DEG);
    expect(atDefault).toBeCloseTo(base, 8);
    expect(atHalf).toBeCloseTo(base * 0.5, 8);
    expect(atMin).toBeCloseTo(base * (MIN_FOV_DEG / DEFAULT_FOV_DEG), 8);
    expect(atMin).toBeLessThan(atDefault);
  });

  test("pitch is clamped to +-85 degrees and roll is strictly zero in look and orbit modes", () => {
    const deg85 = MAX_PITCH_RAD;
    const fpUp = applyFirstPersonLookDrag({ yaw: 0.4, pitch: deg85 - 0.02 }, 0, 500, DEFAULT_LOOK_SENSITIVITY, 1);
    const fpDown = applyFirstPersonLookDrag({ yaw: 0.4, pitch: -deg85 + 0.02 }, 0, -500, DEFAULT_LOOK_SENSITIVITY, 1);
    expect(fpUp.pitch).toBeCloseTo(deg85, 6);
    expect(fpDown.pitch).toBeCloseTo(-deg85, 6);

    const orbUp = applyOrbitLookDrag({ yaw: 0.4, pitch: deg85 - 0.02 }, 0, 500, DEFAULT_ORBIT_SENSITIVITY);
    const orbDown = applyOrbitLookDrag({ yaw: 0.4, pitch: -deg85 + 0.02 }, 0, -500, DEFAULT_ORBIT_SENSITIVITY);
    expect(orbUp.pitch).toBeCloseTo(deg85, 6);
    expect(orbDown.pitch).toBeCloseTo(-deg85, 6);

    // Zero roll: local right vector has Y === 0 and local up vector has positive world Y.
    for (const pitch of [-deg85, -0.5, 0, 0.5, deg85]) {
      for (const yaw of [-2.4, 0, 1.3]) {
        const q = firstPersonQuaternion(yaw, pitch);
        const right = rotateByQuat([1, 0, 0], q);
        const up = rotateByQuat([0, 1, 0], q);
        expect(Math.abs(right[1])).toBeLessThan(1e-6);
        expect(up[1]).toBeGreaterThan(0.08);
      }
    }
  });

  test("damped look angles settle smoothly toward goal without overshoot", () => {
    let cur = { yaw: 0, pitch: 0 };
    const goal = { yaw: 0.5, pitch: 0.3 };
    cur = dampLookAngles(cur, goal, 1 / 60);
    expect(cur.yaw).toBeGreaterThan(0);
    expect(cur.yaw).toBeLessThan(goal.yaw);
    for (let i = 0; i < 60; i++) {
      cur = dampLookAngles(cur, goal, 1 / 60);
    }
    expect(cur.yaw).toBeCloseTo(goal.yaw, 4);
    expect(cur.pitch).toBeCloseTo(goal.pitch, 4);
  });

  test("orbital camera can dip below the horizon over a valley and stops above ground", () => {
    // Target on a 250 m ridge, valley floor at 50 m below the camera: negative pitch is allowed.
    const belowHorizon = clampOrbitPitchAboveGround(250, -0.25, 500, 50, 2);
    expect(belowHorizon).toBeCloseTo(-0.25, 6);

    // Trying to dive below the 50 m valley floor stops cleanly at ground + 2 m clearance.
    const clamped = clampOrbitPitchAboveGround(250, -0.9, 500, 50, 2);
    const pose = orbitCameraPose([0, 250, 0], 0, clamped, 500);
    expect(pose.pos[1]).toBeCloseTo(52, 4);
    expect(clamped).toBeLessThan(0);
  });

  test("ground material filter recognizes ortho terrain tiles and all road/ground surfaces", () => {
    expect(isGroundMaterial("terrain_r0c0")).toBe(true);
    expect(isGroundMaterial("terrain_rm2c3")).toBe(true);
    expect(isGroundMaterial("mat_grass")).toBe(true);
    expect(isGroundMaterial("mat_asphalt")).toBe(true);
    expect(isGroundMaterial("mat_gravel")).toBe(true);
    expect(isGroundMaterial("mat_shoulder")).toBe(true);
    expect(isGroundMaterial("mat_setts")).toBe(true);
    expect(isGroundMaterial("mat_facade")).toBe(false);
    expect(isGroundMaterial("mat_tree")).toBe(false);
  });

  test("aerial WASD accelerates smoothly, brakes smoothly and speeds up with Shift", () => {
    const target = { x: 0, y: 100, z: 0 };
    const fly = { vx: 0, vy: 0, vz: 0 };
    stepAerialFly(target, fly, { forward: 1, strafe: 0, rise: 0, speedMult: 1, sprint: false }, 200, 0, 1 / 60);
    const firstSpeed = Math.hypot(fly.vx, fly.vz);
    expect(firstSpeed).toBeGreaterThan(0);
    for (let i = 0; i < 60; i++) {
      stepAerialFly(target, fly, { forward: 1, strafe: 0, rise: 0, speedMult: 1, sprint: false }, 200, 0, 1 / 60);
    }
    const cruiseSpeed = Math.hypot(fly.vx, fly.vz);
    expect(cruiseSpeed).toBeGreaterThan(firstSpeed * 3);

    const sprintTarget = { x: 0, y: 100, z: 0 };
    const sprintFly = { vx: 0, vy: 0, vz: 0 };
    for (let i = 0; i < 60; i++) {
      stepAerialFly(sprintTarget, sprintFly, { forward: 1, strafe: 0, rise: 0, speedMult: 1, sprint: true }, 200, 0, 1 / 60);
    }
    expect(Math.hypot(sprintFly.vx, sprintFly.vz)).toBeCloseTo(cruiseSpeed * AERIAL_SPRINT_FACTOR, 1);

    // Braking slows smoothly to zero.
    stepAerialFly(target, fly, { forward: 0, strafe: 0, rise: 0, speedMult: 1, sprint: false }, 200, 0, 1 / 60);
    const afterOneBrake = Math.hypot(fly.vx, fly.vz);
    expect(afterOneBrake).toBeGreaterThan(0);
    expect(afterOneBrake).toBeLessThan(cruiseSpeed);
    for (let i = 0; i < 120; i++) {
      stepAerialFly(target, fly, { forward: 0, strafe: 0, rise: 0, speedMult: 1, sprint: false }, 200, 0, 1 / 60);
    }
    expect(Math.hypot(fly.vx, fly.vz)).toBe(0);
  });

  test("aerial zoom over hilly terrain keeps camera >= clearance without changing pitch", () => {
    const pitch = -0.2;
    const yaw = 0.5;
    let targetY = 10;
    const groundAt = (x: number, z: number) => 25 + Math.sin(x * 0.05) * 8 + Math.cos(z * 0.05) * 8;
    for (const dist of [400, 250, 120, 40, 200, 600]) {
      const pose = orbitCameraPose([0, targetY, 0], yaw, pitch, dist);
      const groundY = groundAt(pose.pos[0], pose.pos[2]);
      const lift = orbitGroundLift(targetY, pitch, dist, groundY, MIN_ORBIT_GROUND_CLEARANCE_M);
      targetY += lift;
      const lifted = orbitCameraPose([0, targetY, 0], yaw, pitch, dist);
      expect(lifted.pos[1]).toBeGreaterThanOrEqual(groundY + MIN_ORBIT_GROUND_CLEARANCE_M - 1e-6);
    }
  });
});

describe("building collision and box extraction", () => {
  const house = { minX: 10, minY: 0, minZ: 10, maxX: 20, maxY: 8, maxZ: 20 };

  test("walking directly or diagonally into a building keeps the camera outside and slides along walls", () => {
    const prev = { x: 8, y: 1.7, z: 14 };
    const stepIntoWall = { x: 11, y: 1.7, z: 16 };
    const resolved = resolveBuildingCollision(prev, stepIntoWall, [house], 0.8);
    expect(isInsideBuildingBox(resolved, house, 0.79)).toBe(false);
    expect(resolved.x).toBeCloseTo(9.2, 6);
    // Z slides smoothly along the west wall.
    expect(resolved.z).toBeCloseTo(16, 6);
  });

  test("dropping inside a building box pushes the camera safely outside", () => {
    const inside = { x: 13, y: 1.7, z: 15 };
    const resolved = resolveBuildingCollision(inside, inside, [house], 0.8);
    expect(isInsideBuildingBox(resolved, house, 0.79)).toBe(false);
    expect(resolved.x).toBeCloseTo(9.2, 6);
  });

  test("extractBuildingBoxes builds tight boxes from building meshes and falls back to preview buildings", () => {
    const verts = new Float32Array([
      10, 0, 20,
      16, 0, 20,
      16, 7, 28,
      10, 7, 28,
    ]);
    const boxes = extractBuildingBoxes(
      verts.buffer,
      [
        { name: "1WALL_bldg_42", vertex_count: 4, position_byte_offset: 0 },
        { name: "1PAVEMENT_bldg_42_apron", vertex_count: 4, position_byte_offset: 0 },
      ],
      []
    );
    expect(boxes.length).toBe(1);
    expect(boxes[0]).toEqual({ minX: 10, minY: 0, minZ: 20, maxX: 16, maxY: 7, maxZ: 28 });

    const fallback = extractBuildingBoxes(new ArrayBuffer(0), [], [
      { x: 50, y: 2, z: -30, width_m: 10, depth_m: 8, height_m: 6 },
    ]);
    expect(fallback).toEqual([{ minX: 45, minY: 2, minZ: -34, maxX: 55, maxY: 8, maxZ: -26 }]);
  });
});

describe("back to the aerial orbit", () => {
  test("the orbit picks up exactly where the street camera left off", () => {
    const pos = { x: 120, y: 725.5, z: -40 };
    const yaw = 0.9;
    const pitch = 0.35;
    const dist = 650;
    const target = aerialReturnTarget(pos, yaw, pitch, dist);
    const outPos = { x: 0, y: 0, z: 0 };
    const outQuat = { x: 0, y: 0, z: 0, w: 1 };
    writeOrbitCameraPose(target.x, target.y, target.z, yaw, -pitch, dist, outPos, outQuat);

    expect(outPos.x).toBeCloseTo(pos.x, 6);
    expect(outPos.y).toBeCloseTo(pos.y, 6);
    expect(outPos.z).toBeCloseTo(pos.z, 6);
    const look = firstPersonQuaternion(yaw, pitch);
    expect(outQuat.x).toBeCloseTo(look[0], 6);
    expect(outQuat.y).toBeCloseTo(look[1], 6);
    expect(outQuat.z).toBeCloseTo(look[2], 6);
    expect(outQuat.w).toBeCloseTo(look[3], 6);
  });

  test("looking up, down or backwards into the sky never moves the camera", () => {
    const pos = { x: -8, y: 60, z: 310 };
    for (const pitch of [-1.2, -0.4, 0, 0.7, 1.45]) {
      for (const yaw of [-2.8, 0, 1.9]) {
        const target = aerialReturnTarget(pos, yaw, pitch, 120);
        const outPos = { x: 0, y: 0, z: 0 };
        const outQuat = { x: 0, y: 0, z: 0, w: 1 };
        writeOrbitCameraPose(target.x, target.y, target.z, yaw, -pitch, 120, outPos, outQuat);
        expect(Math.hypot(outPos.x - pos.x, outPos.y - pos.y, outPos.z - pos.z)).toBeLessThan(
          1e-6
        );
      }
    }
  });
});
