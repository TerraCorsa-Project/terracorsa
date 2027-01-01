// SPDX-License-Identifier: AGPL-3.0-or-later

// What each mouse gesture means in the 3D view. The mapping follows Google Earth: dragging with
// the left button orbits, dragging with the right or the middle button pans, the wheel zooms and a
// stationary right click opens the menu. Kept free of the DOM so the table can be tested.

import type { CameraMode } from "./types";

export type DragAction = "orbit" | "pan" | "look" | "none";

/** Mouse button number (0 left, 1 middle, 2 right) and camera mode to what the drag does. */
export function dragActionFor(button: number, camMode: CameraMode): DragAction {
  if (camMode === "aerial") {
    if (button === 0) return "orbit";
    if (button === 1 || button === 2) return "pan";
    return "none";
  }
  // At street level there is nothing to orbit or pan: dragging turns the head.
  if (button === 0 || button === 2) return "look";
  return "none";
}

export type WheelAction = "distance" | "fov";

/** The wheel always zooms; at street level it does so with the field of view. */
export function wheelActionFor(camMode: CameraMode): WheelAction {
  return camMode === "aerial" ? "distance" : "fov";
}

export const MIN_DISTANCE_M = 8;
export const MAX_DISTANCE_M = 5000;
export const MIN_FOV_DEG = 25;
export const MAX_FOV_DEG = 85;
export const DEFAULT_FOV_DEG = 62;
/** Maximum pitch above or below the horizon (85 degrees), preventing inversion and roll. */
export const MAX_PITCH_RAD = (85 * Math.PI) / 180;

/** Base mouse sensitivity for orbital dragging (radians per shaped CSS pixel). */
export const DEFAULT_ORBIT_SENSITIVITY = 0.0022;
/**
 * Base mouse sensitivity for first-person look (radians per shaped CSS pixel, equal horizontally
 * and vertically), scaled proportionally with the active field of view.
 */
export const DEFAULT_LOOK_SENSITIVITY = 0.0014;
export const MIN_MOUSE_SENSITIVITY = 0.1;
export const MAX_MOUSE_SENSITIVITY = 2.5;
export const MOUSE_SENSITIVITY_KEY = "terracorsa.mouse-sensitivity.v1";

export const DEFAULT_MOVE_SPEED = 1.0;
export const MIN_MOVE_SPEED = 0.2;
export const MAX_MOVE_SPEED = 4.0;
export const MOVE_SPEED_KEY = "terracorsa.move-speed.v1";

export const MIN_ORBIT_GROUND_CLEARANCE_M = 2.0;
export const BUILDING_COLLISION_MARGIN_M = 0.8;
export const ORBIT_ZOOM_RATE = 0.0011;
export const FOV_ZOOM_RATE = 0.0009;
export const LOOK_DAMP_S = 0.045;
export const ZOOM_DAMP_S = 0.075;
export const TARGET_PAN_DAMP_S = 0.055;
export const AERIAL_ACCEL_S = 0.09;
export const AERIAL_BRAKE_S = 0.08;
export const AERIAL_SPRINT_FACTOR = 2.5;

const GROUND_MATERIAL_NAMES = new Set([
  "mat_grass",
  "mat_asphalt",
  // Los tonos de asfalto sacados de la foto aérea.
  "mat_asphalt_t0",
  "mat_asphalt_t1",
  "mat_asphalt_t2",
  "mat_asphalt_t3",
  "mat_asphalt_t4",
  "mat_asphalt_worn",
  "mat_pavement",
  "mat_setts",
  "mat_dirt",
  "mat_gravel",
  "mat_shoulder",
  "mat_curb",
  "mat_kerb",
  "mat_rock",
  "mat_stone",
  "mat_concrete",
  "mat_water",
  "terrain",
]);

/** True when a `.kn5` material represents terrain, road or ground surface. */
export function isGroundMaterial(materialName: string): boolean {
  return GROUND_MATERIAL_NAMES.has(materialName) || materialName.startsWith("terrain_");
}

function clamp(value: number, min: number, max: number): number {
  return Math.min(max, Math.max(min, value));
}

function finiteOr(value: number, fallback: number): number {
  return Number.isFinite(value) ? value : fallback;
}

/** Clamps camera pitch within `[-85°, +85°]` so the view never flips upside down. */
export function clampPitchRad(rad: number): number {
  return clamp(finiteOr(rad, 0), -MAX_PITCH_RAD, MAX_PITCH_RAD);
}

/**
 * Scales look sensitivity proportionally to the active field of view so zoomed-in views remain
 * steady instead of whipping across the screen.
 */
export function fovScaledSensitivity(
  baseSensitivity: number,
  fovDeg = DEFAULT_FOV_DEG,
  referenceFovDeg = DEFAULT_FOV_DEG
): number {
  const base =
    Number.isFinite(baseSensitivity) && baseSensitivity > 0
      ? baseSensitivity
      : DEFAULT_LOOK_SENSITIVITY;
  const fov = clamp(finiteOr(fovDeg, referenceFovDeg), MIN_FOV_DEG, MAX_FOV_DEG);
  const ref = Math.max(1, finiteOr(referenceFovDeg, DEFAULT_FOV_DEG));
  return base * (fov / ref);
}

/**
 * Applies a smooth, non-linear acceleration curve to raw pixel deltas: micro-movements get fine
 * precision (~0.40x) while broader sweeps ramp smoothly without sudden jumps.
 */
export function shapeMouseDelta(deltaPx: number, referencePx = 22): number {
  const d = finiteOr(deltaPx, 0);
  if (d === 0) return 0;
  const ref = Math.max(1, finiteOr(referencePx, 22));
  const absD = Math.abs(d);
  const gain = 0.4 + 0.8 * (1 - Math.exp(-absD / ref));
  return d * gain;
}

/** Orbit distance after a wheel notch, proportional to distance and kept within limits. */
export function zoomedDistance(distanceM: number, deltaY: number): number {
  const distance = clamp(
    finiteOr(distanceM, (MIN_DISTANCE_M + MAX_DISTANCE_M) / 2),
    MIN_DISTANCE_M,
    MAX_DISTANCE_M
  );
  const delta = clamp(finiteOr(deltaY, 0), -10000, 10000);
  const factor = Math.exp(delta * ORBIT_ZOOM_RATE);
  return clamp(distance * factor, MIN_DISTANCE_M, MAX_DISTANCE_M);
}

/** Field of view in degrees after a wheel notch, proportional to current FOV. */
export function zoomedFov(fovDeg: number, deltaY: number): number {
  const fov = clamp(finiteOr(fovDeg, DEFAULT_FOV_DEG), MIN_FOV_DEG, MAX_FOV_DEG);
  const delta = clamp(finiteOr(deltaY, 0), -10000, 10000);
  const factor = Math.exp(delta * FOV_ZOOM_RATE);
  return clamp(fov * factor, MIN_FOV_DEG, MAX_FOV_DEG);
}

export type DoubleClickAction = "zoom-to-point" | "none";

/** A double click flies the aerial camera to the point; at street level it does nothing. */
export function doubleClickActionFor(camMode: CameraMode): DoubleClickAction {
  return camMode === "aerial" ? "zoom-to-point" : "none";
}

export interface EscapeContext {
  menuOpen: boolean;
  camMode: CameraMode;
}

export type EscapeAction = "close-menus" | "back-to-aerial" | "none";

/** Escape closes whatever is open and otherwise leaves the street camera for the aerial orbit. */
export function escapeAction(context: EscapeContext): EscapeAction {
  if (context.menuOpen) return "close-menus";
  if (context.camMode === "street") return "back-to-aerial";
  return "none";
}

export function clampMouseSensitivity(value: number): number {
  if (!Number.isFinite(value)) return 1.0;
  return clamp(value, MIN_MOUSE_SENSITIVITY, MAX_MOUSE_SENSITIVITY);
}

export function clampMoveSpeed(value: number): number {
  if (!Number.isFinite(value)) return DEFAULT_MOVE_SPEED;
  return clamp(value, MIN_MOVE_SPEED, MAX_MOVE_SPEED);
}

/** Wraps an angle in radians into `(-PI, PI]` so full 360-degree rotation never overflows or locks. */
export function wrapAngleRad(rad: number): number {
  if (!Number.isFinite(rad)) return 0;
  let a = (rad + Math.PI) % (2 * Math.PI);
  if (a <= 0) a += 2 * Math.PI;
  return a - Math.PI;
}

export interface LookAngles {
  yaw: number;
  pitch: number;
}

/**
 * First-person mouse drag using "grab the world" semantics: dragging down (`dy > 0`) pitches the
 * view up; dragging right (`dx > 0`) turns the view left. Uses smooth non-linear acceleration and
 * clamps pitch to `±85°` so there is never any roll or inversion.
 */
export function applyFirstPersonLookDrag(
  angles: LookAngles,
  dx: number,
  dy: number,
  sensitivity = DEFAULT_LOOK_SENSITIVITY,
  yawSign: 1 | -1 = 1
): LookAngles {
  const safeDx = shapeMouseDelta(dx);
  const safeDy = shapeMouseDelta(dy);
  const sens =
    Number.isFinite(sensitivity) && sensitivity > 0 ? sensitivity : DEFAULT_LOOK_SENSITIVITY;
  return {
    yaw: wrapAngleRad(angles.yaw + safeDx * sens * yawSign),
    pitch: clampPitchRad(angles.pitch + safeDy * sens),
  };
}

/**
 * Orbital mouse drag with smooth non-linear acceleration and `±85°` pitch bounds (zero roll).
 */
export function applyOrbitLookDrag(
  angles: LookAngles,
  dx: number,
  dy: number,
  sensitivity = DEFAULT_ORBIT_SENSITIVITY
): LookAngles {
  const safeDx = shapeMouseDelta(dx);
  const safeDy = shapeMouseDelta(dy);
  const sens =
    Number.isFinite(sensitivity) && sensitivity > 0 ? sensitivity : DEFAULT_ORBIT_SENSITIVITY;
  return {
    yaw: wrapAngleRad(angles.yaw - safeDx * sens),
    pitch: clampPitchRad(angles.pitch + safeDy * sens),
  };
}

/** Exponentially damps yaw (shortest arc) and pitch toward goal angles without jumping. */
export function dampLookAngles(
  current: LookAngles,
  goal: LookAngles,
  dt: number,
  tau = LOOK_DAMP_S
): LookAngles {
  const step = clamp(finiteOr(dt, 0), 0, 0.1);
  if (step <= 0) {
    return { yaw: wrapAngleRad(current.yaw), pitch: clampPitchRad(current.pitch) };
  }
  const alpha = 1 - Math.exp(-step / Math.max(1e-4, tau));
  const yawDiff = wrapAngleRad(goal.yaw - current.yaw);
  return {
    yaw: wrapAngleRad(current.yaw + yawDiff * alpha),
    pitch: clampPitchRad(current.pitch + (clampPitchRad(goal.pitch) - current.pitch) * alpha),
  };
}

/** Exponentially damps a scalar value toward a goal. */
export function dampScalar(current: number, goal: number, dt: number, tau: number): number {
  const cur = finiteOr(current, goal);
  const tgt = finiteOr(goal, cur);
  const step = clamp(finiteOr(dt, 0), 0, 0.1);
  if (step <= 0) return cur;
  const alpha = 1 - Math.exp(-step / Math.max(1e-4, tau));
  return cur + (tgt - cur) * alpha;
}

export interface QuatLike {
  x: number;
  y: number;
  z: number;
  w: number;
}

/**
 * Writes `qYaw(yaw) * qPitch(pitch)` into `out` with pitch clamped to `±85°`, guaranteeing zero
 * roll and no gimbal lock.
 */
export function writeFirstPersonQuaternion(
  yaw: number,
  pitch: number,
  out: QuatLike
): QuatLike {
  const hy = finiteOr(yaw, 0) * 0.5;
  const hp = clampPitchRad(pitch) * 0.5;
  const sy = Math.sin(hy);
  const cy = Math.cos(hy);
  const sp = Math.sin(hp);
  const cp = Math.cos(hp);
  out.x = cy * sp;
  out.y = sy * cp;
  out.z = -sy * sp;
  out.w = cy * cp;
  return out;
}

export function firstPersonQuaternion(
  yaw: number,
  pitch: number
): [number, number, number, number] {
  const q = { x: 0, y: 0, z: 0, w: 1 };
  writeFirstPersonQuaternion(yaw, pitch, q);
  return [q.x, q.y, q.z, q.w];
}

export interface Vec3Like {
  x: number;
  y: number;
  z: number;
}

/**
 * Writes orbital camera position and quaternion into pre-allocated outputs (zero heap churn per
 * frame). Supports full 360-degree pitch without gimbal lock.
 */
export function writeOrbitCameraPose(
  targetX: number,
  targetY: number,
  targetZ: number,
  yaw: number,
  pitch: number,
  dist: number,
  outPos: Vec3Like,
  outQuat: QuatLike
): void {
  const cosP = Math.cos(pitch);
  const sinP = Math.sin(pitch);
  const sinY = Math.sin(yaw);
  const cosY = Math.cos(yaw);
  outPos.x = targetX + dist * cosP * sinY;
  outPos.y = targetY + dist * sinP;
  outPos.z = targetZ + dist * cosP * cosY;
  writeFirstPersonQuaternion(yaw, -pitch, outQuat);
}

export function orbitCameraPose(
  target: readonly [number, number, number],
  yaw: number,
  pitch: number,
  dist: number
): { pos: [number, number, number]; quat: [number, number, number, number] } {
  const pos = { x: 0, y: 0, z: 0 };
  const quat = { x: 0, y: 0, z: 0, w: 1 };
  writeOrbitCameraPose(target[0], target[1], target[2], yaw, pitch, dist, pos, quat);
  return {
    pos: [pos.x, pos.y, pos.z],
    quat: [quat.x, quat.y, quat.z, quat.w],
  };
}

/**
 * Orbit target that puts the aerial camera exactly where the street camera is, looking the same
 * way: `writeOrbitCameraPose` with `yaw` and `-pitch` then reproduces `pos` to the millimetre, so
 * leaving the street for the orbit never makes the camera jump.
 */
export function aerialReturnTarget(
  pos: Vec3Like,
  yaw: number,
  pitch: number,
  dist: number
): Vec3Like {
  const d = Number.isFinite(dist) ? dist : MIN_DISTANCE_M;
  const y = wrapAngleRad(yaw);
  const p = wrapAngleRad(pitch);
  const cosP = Math.cos(p);
  return {
    x: pos.x - d * cosP * Math.sin(y),
    y: pos.y + d * Math.sin(p),
    z: pos.z - d * cosP * Math.cos(y),
  };
}

/**
 * Keeps the orbital camera above `groundY + minClearanceM` instead of clamping pitch to a fixed
 * angle, so the camera can orbit below the horizon over valleys while never penetrating terrain.
 */
export function clampOrbitPitchAboveGround(
  targetY: number,
  pitch: number,
  dist: number,
  groundY: number,
  minClearanceM = MIN_ORBIT_GROUND_CLEARANCE_M
): number {
  const safeDist = Math.max(1e-3, finiteOr(dist, MIN_DISTANCE_M));
  const minY = groundY + minClearanceM;
  const cy = targetY + safeDist * Math.sin(pitch);
  if (cy >= minY) return pitch;
  const sinMin = clamp((minY - targetY) / safeDist, -1, 1);
  const asinMin = Math.asin(sinMin);
  return Math.cos(pitch) >= 0 ? asinMin : wrapAngleRad(Math.PI - asinMin);
}

/**
 * How much the orbit target has to rise for the camera to clear the ground by `minClearanceM`.
 *
 * The pitch clamp alone cannot save an orbit whose target the pan has pushed under the terrain:
 * the camera then hangs below the valley floor whatever angle it looks at. Lifting the target by
 * this amount leaves the camera exactly on the minimum height.
 */
export function orbitGroundLift(
  targetY: number,
  pitch: number,
  dist: number,
  groundY: number,
  minClearanceM = MIN_ORBIT_GROUND_CLEARANCE_M
): number {
  const safeDist = Math.max(1e-3, finiteOr(dist, MIN_DISTANCE_M));
  const cameraY = finiteOr(targetY, 0) + safeDist * Math.sin(finiteOr(pitch, 0));
  const minY = finiteOr(groundY, 0) + minClearanceM;
  return Math.max(0, minY - cameraY);
}

/**
 * Shifts the orbit target toward `cursorPoint` when zooming in so the point under the cursor
 * stays fixed while heading (`yaw`) and pitch remain completely unchanged.
 */
export function zoomTargetTowardPoint(
  target: Vec3Like,
  cursorPoint: Vec3Like | null | undefined,
  prevDist: number,
  nextDist: number
): Vec3Like {
  if (
    !cursorPoint ||
    !Number.isFinite(cursorPoint.x) ||
    !Number.isFinite(cursorPoint.y) ||
    !Number.isFinite(cursorPoint.z) ||
    !Number.isFinite(prevDist) ||
    prevDist <= 1e-6
  ) {
    return { x: target.x, y: target.y, z: target.z };
  }
  const ratio = nextDist / prevDist;
  if (!Number.isFinite(ratio) || ratio >= 1) {
    return { x: target.x, y: target.y, z: target.z };
  }
  return {
    x: cursorPoint.x + (target.x - cursorPoint.x) * ratio,
    y: cursorPoint.y + (target.y - cursorPoint.y) * ratio,
    z: cursorPoint.z + (target.z - cursorPoint.z) * ratio,
  };
}

export interface AerialFlyState {
  vx: number;
  vy: number;
  vz: number;
}

export interface AerialFlyInput {
  forward: number;
  strafe: number;
  rise: number;
  speedMult?: number;
  sprint?: boolean;
}

/**
 * Advances aerial WASD velocity with short exponential acceleration and braking and moves `target`
 * along the horizontal heading without sudden starts or stops.
 */
export function stepAerialFly(
  target: Vec3Like,
  fly: AerialFlyState,
  input: AerialFlyInput,
  dist: number,
  yaw: number,
  dt: number
): void {
  const step = clamp(finiteOr(dt, 0), 0, 0.1);
  if (step <= 0) return;

  let forward = clamp(finiteOr(input.forward, 0), -1, 1);
  let strafe = clamp(finiteOr(input.strafe, 0), -1, 1);
  const mag = Math.hypot(forward, strafe);
  if (mag > 1) {
    forward /= mag;
    strafe /= mag;
  }
  const rise = clamp(finiteOr(input.rise, 0), -1, 1);
  const speedMult = clampMoveSpeed(input.speedMult ?? DEFAULT_MOVE_SPEED);
  const safeDist = clamp(finiteOr(dist, 650), MIN_DISTANCE_M, MAX_DISTANCE_M);
  const baseSpeed =
    Math.max(18, safeDist * 0.45) * speedMult * (input.sprint ? AERIAL_SPRINT_FACTOR : 1.0);

  const fwdX = -Math.sin(yaw);
  const fwdZ = -Math.cos(yaw);
  const rightX = Math.cos(yaw);
  const rightZ = -Math.sin(yaw);

  const wantedVx = (fwdX * forward + rightX * strafe) * baseSpeed;
  const wantedVz = (fwdZ * forward + rightZ * strafe) * baseSpeed;
  const wantedVy = rise * baseSpeed * 0.45;

  const activeXZ = forward !== 0 || strafe !== 0;
  const activeY = rise !== 0;
  const alphaXZ = 1 - Math.exp(-step / (activeXZ ? AERIAL_ACCEL_S : AERIAL_BRAKE_S));
  const alphaY = 1 - Math.exp(-step / (activeY ? AERIAL_ACCEL_S : AERIAL_BRAKE_S));

  fly.vx += (wantedVx - fly.vx) * alphaXZ;
  fly.vz += (wantedVz - fly.vz) * alphaXZ;
  fly.vy += (wantedVy - fly.vy) * alphaY;

  if (!activeXZ && Math.hypot(fly.vx, fly.vz) < 1e-3) {
    fly.vx = 0;
    fly.vz = 0;
  }
  if (!activeY && Math.abs(fly.vy) < 1e-3) {
    fly.vy = 0;
  }

  target.x += fly.vx * step;
  target.y += fly.vy * step;
  target.z += fly.vz * step;
}

/** Axis-aligned building bounding box in local scene metres. */
export interface BuildingBox {
  minX: number;
  minY: number;
  minZ: number;
  maxX: number;
  maxY: number;
  maxZ: number;
}

/** True when `pos` lies inside `box` (expanded by `margin` on all faces). */
export function isInsideBuildingBox(
  pos: Vec3Like,
  box: BuildingBox,
  margin = BUILDING_COLLISION_MARGIN_M
): boolean {
  const m = Math.max(0, finiteOr(margin, BUILDING_COLLISION_MARGIN_M));
  return (
    pos.x > box.minX - m &&
    pos.x < box.maxX + m &&
    pos.y > box.minY - m &&
    pos.y < box.maxY + m &&
    pos.z > box.minZ - m &&
    pos.z < box.maxZ + m
  );
}

/**
 * Resolves a step from `prevPos` to `nextPos` against building boxes so the camera stays outside
 * walls and roofs, sliding smoothly along faces instead of snagging or entering buildings.
 */
export function resolveBuildingCollision(
  prevPos: Vec3Like,
  nextPos: Vec3Like,
  boxes: readonly BuildingBox[] | null | undefined,
  margin = BUILDING_COLLISION_MARGIN_M
): Vec3Like {
  const out = { x: nextPos.x, y: nextPos.y, z: nextPos.z };
  if (!boxes || boxes.length === 0) return out;
  const m = Math.max(0, finiteOr(margin, BUILDING_COLLISION_MARGIN_M));

  for (let pass = 0; pass < 2; pass++) {
    let adjusted = false;
    for (let i = 0; i < boxes.length; i++) {
      const b = boxes[i];
      const minX = b.minX - m;
      const maxX = b.maxX + m;
      const minY = b.minY - m;
      const maxY = b.maxY + m;
      const minZ = b.minZ - m;
      const maxZ = b.maxZ + m;
      if (
        out.x <= minX ||
        out.x >= maxX ||
        out.y <= minY ||
        out.y >= maxY ||
        out.z <= minZ ||
        out.z >= maxZ
      ) {
        continue;
      }
      adjusted = true;
      if (prevPos.y >= maxY - 1e-4) {
        out.y = maxY;
        continue;
      }
      const cameFromLeft = prevPos.x <= minX + 1e-4;
      const cameFromRight = prevPos.x >= maxX - 1e-4;
      const cameFromBack = prevPos.z <= minZ + 1e-4;
      const cameFromFront = prevPos.z >= maxZ - 1e-4;
      if (cameFromLeft && !cameFromBack && !cameFromFront) {
        out.x = minX;
      } else if (cameFromRight && !cameFromBack && !cameFromFront) {
        out.x = maxX;
      } else if (cameFromBack && !cameFromLeft && !cameFromRight) {
        out.z = minZ;
      } else if (cameFromFront && !cameFromLeft && !cameFromRight) {
        out.z = maxZ;
      } else {
        const dxMin = out.x - minX;
        const dxMax = maxX - out.x;
        const dzMin = out.z - minZ;
        const dzMax = maxZ - out.z;
        const dyTop = maxY - out.y;
        const minHoriz = Math.min(dxMin, dxMax, dzMin, dzMax);
        if (dyTop < minHoriz && dyTop < 1.5) {
          out.y = maxY;
        } else if (dxMin === minHoriz) {
          out.x = minX;
        } else if (dxMax === minHoriz) {
          out.x = maxX;
        } else if (dzMin === minHoriz) {
          out.z = minZ;
        } else {
          out.z = maxZ;
        }
      }
    }
    if (!adjusted) break;
  }
  return out;
}

const BUILDING_MESH_ID_RE = /^(?:1WALL_|roof_)?bldg_(\d+)(?:$|_)/;

/**
 * Extracts tight axis-aligned building bounding boxes from individual `.kn5` building meshes
 * (`1WALL_bldg_<id>`, `roof_bldg_<id>`, `bldg_<id>_*`), falling back to `fallbackBuildings` when
 * no per-building meshes are present.
 */
export function extractBuildingBoxes(
  buffers: ArrayBuffer,
  meshes: readonly {
    name: string;
    vertex_count: number;
    position_byte_offset: number;
  }[],
  fallbackBuildings?: readonly {
    x: number;
    y: number;
    z: number;
    width_m: number;
    depth_m: number;
    height_m: number;
  }[]
): BuildingBox[] {
  const byId = new Map<string, BuildingBox>();
  for (let i = 0; i < meshes.length; i++) {
    const mesh = meshes[i];
    const match = BUILDING_MESH_ID_RE.exec(mesh.name);
    if (!match) continue;
    const byteLen = mesh.vertex_count * 3 * 4;
    if (mesh.vertex_count <= 0 || mesh.position_byte_offset + byteLen > buffers.byteLength) {
      continue;
    }
    const positions = new Float32Array(buffers, mesh.position_byte_offset, mesh.vertex_count * 3);
    let box = byId.get(match[1]);
    for (let j = 0; j < positions.length; j += 3) {
      const x = positions[j];
      const y = positions[j + 1];
      const z = positions[j + 2];
      if (!Number.isFinite(x) || !Number.isFinite(y) || !Number.isFinite(z)) continue;
      if (!box) {
        box = { minX: x, minY: y, minZ: z, maxX: x, maxY: y, maxZ: z };
        byId.set(match[1], box);
      } else {
        if (x < box.minX) box.minX = x;
        if (x > box.maxX) box.maxX = x;
        if (y < box.minY) box.minY = y;
        if (y > box.maxY) box.maxY = y;
        if (z < box.minZ) box.minZ = z;
        if (z > box.maxZ) box.maxZ = z;
      }
    }
  }
  if (byId.size > 0) {
    return Array.from(byId.values());
  }
  if (!fallbackBuildings || fallbackBuildings.length === 0) return [];
  const boxes: BuildingBox[] = [];
  for (let i = 0; i < fallbackBuildings.length; i++) {
    const b = fallbackBuildings[i];
    if (
      !Number.isFinite(b.x) ||
      !Number.isFinite(b.y) ||
      !Number.isFinite(b.z) ||
      !Number.isFinite(b.width_m) ||
      !Number.isFinite(b.depth_m) ||
      !Number.isFinite(b.height_m)
    ) {
      continue;
    }
    const hw = Math.max(0.5, b.width_m * 0.5);
    const hd = Math.max(0.5, b.depth_m * 0.5);
    boxes.push({
      minX: b.x - hw,
      maxX: b.x + hw,
      minY: b.y,
      maxY: b.y + Math.max(1, b.height_m),
      minZ: b.z - hd,
      maxZ: b.z + hd,
    });
  }
  return boxes;
}
