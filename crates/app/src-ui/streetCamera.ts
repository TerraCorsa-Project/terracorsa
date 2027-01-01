// SPDX-License-Identifier: AGPL-3.0-or-later

// The street camera is the ground-level half of the single 3D view: "Caer aquí" drops it at eye
// height and from there WASD walks, E/Q (space/ctrl) climbs and the ground under it is followed
// through a first-order filter, so stepping from one ground mesh to the next never makes the
// height hop. Pure maths, no renderer, so every number can be pinned by the tests.

import {
  clampPitchRad,
  resolveBuildingCollision,
  type BuildingBox,
} from "./viewerInput";

export interface StreetCameraState {
  x: number;
  z: number;
  /** Ground height under the camera, already filtered. */
  groundY: number;
  /** Metres above `groundY`: 1.7 m when standing, as high as the user wants when climbing. */
  heightAboveGround: number;
  /** Horizontal walking velocity in m/s for smooth acceleration and braking. */
  vx: number;
  vz: number;
  /** Vertical speed in m/s, positive upwards. */
  climbMps: number;
  yaw: number;
  pitch: number;
}

export interface StreetCameraInput {
  /** -1 back .. 1 forward, along the heading and never along the pitch. */
  forward: number;
  /** -1 left .. 1 right. */
  strafe: number;
  /** -1 down .. 1 up (Q/E, space/ctrl, L1/R1). */
  rise: number;
  /** The camera-speed slider, 1 being the base walking speed. */
  speedMult?: number;
  sprint?: boolean;
}

/** Height of the camera over the ground once it has landed: the eyes of a person. */
export const EYE_HEIGHT_M = 1.7;
/** The camera never sinks below 1.5 m above the terrain, even holding "down" over flat ground. */
export const MIN_HEIGHT_ABOVE_GROUND_M = 1.5;
/** Above this height the street camera hands the view back to the aerial orbit, pose intact. */
export const AERIAL_HANDOVER_HEIGHT_M = 240;
/** Walking speed in m/s at 1x. */
export const WALK_SPEED_MPS = 22.5;
/** Sprint multiplier for Shift, as in the aerial view. */
export const SPRINT_FACTOR = 3.0;
/** First-order horizontal acceleration and braking response times in seconds. */
export const WALK_ACCEL_S = 0.08;
export const WALK_BRAKE_S = 0.07;
/** Top vertical speed in m/s: the ceiling is the aerial handover, not a number of metres. */
export const CLIMB_SPEED_MPS = 9.0;
/** First-order response of the climb: seconds to reach 63 % of the asked vertical speed. */
export const CLIMB_RESPONSE_S = 0.18;
/** First-order filter of the ground height under the camera. */
export const GROUND_FILTER_S = 0.12;

function finiteOr(value: number, fallback: number): number {
  return Number.isFinite(value) ? value : fallback;
}

function clamp(value: number, min: number, max: number): number {
  return Math.min(max, Math.max(min, value));
}

export function createStreetCamera(
  x: number,
  z: number,
  groundY: number,
  yaw = 0,
  pitch = 0
): StreetCameraState {
  return {
    x: finiteOr(x, 0),
    z: finiteOr(z, 0),
    groundY: finiteOr(groundY, 0),
    heightAboveGround: EYE_HEIGHT_M,
    vx: 0,
    vz: 0,
    climbMps: 0,
    yaw: finiteOr(yaw, 0),
    pitch: clampPitchRad(pitch),
  };
}

/** "Caer aquí": eye height over the point, level, keeping the heading the aerial view had. */
export function landCamera(
  x: number,
  z: number,
  groundY: number,
  yaw = 0
): StreetCameraState {
  return createStreetCamera(x, z, groundY, yaw, 0);
}

export function cameraY(state: StreetCameraState): number {
  return state.groundY + state.heightAboveGround;
}

export function reachedAerialHeight(state: StreetCameraState): boolean {
  return state.heightAboveGround >= AERIAL_HANDOVER_HEIGHT_M;
}

/**
 * One step of the ground filter. A failed sample (the ray missed every ground mesh, or a mesh
 * returned a broken value) keeps the last height instead of dropping the camera to 0 while the
 * terrain streams in.
 */
export function followGround(
  previousY: number,
  sample: number | null | undefined,
  dt: number,
  tau = GROUND_FILTER_S
): number {
  const previous = finiteOr(previousY, 0);
  if (typeof sample !== "number" || !Number.isFinite(sample)) return previous;
  const step = clamp(finiteOr(dt, 0), 0, 0.1);
  if (step <= 0) return previous;
  const alpha = 1 - Math.exp(-step / Math.max(1e-4, tau));
  return previous + (sample - previous) * alpha;
}

/**
 * Advances the street camera one frame in place: horizontal walk along the heading, filtered
 * ground follow and a smoothed vertical speed. `sampleGround` returns the ground height under a
 * point, or null when nothing was hit there.
 */
export function stepStreetCamera(
  state: StreetCameraState,
  input: StreetCameraInput,
  dt: number,
  sampleGround: (x: number, z: number) => number | null,
  buildings?: readonly BuildingBox[]
): void {
  const step = clamp(finiteOr(dt, 0), 0, 0.1);
  if (step <= 0) return;

  const prevX = state.x;
  const prevY = cameraY(state);
  const prevZ = state.z;

  let forward = clamp(finiteOr(input.forward, 0), -1, 1);
  let strafe = clamp(finiteOr(input.strafe, 0), -1, 1);
  const magnitude = Math.hypot(forward, strafe);
  if (magnitude > 1) {
    forward /= magnitude;
    strafe /= magnitude;
  }
  const speedMult = clamp(finiteOr(input.speedMult ?? 1, 1), 0.1, 5);
  const speed = WALK_SPEED_MPS * speedMult * (input.sprint ? SPRINT_FACTOR : 1);
  const fwdX = -Math.sin(state.yaw);
  const fwdZ = -Math.cos(state.yaw);
  const rightX = Math.cos(state.yaw);
  const rightZ = -Math.sin(state.yaw);
  const wantedVx = (fwdX * forward + rightX * strafe) * speed;
  const wantedVz = (fwdZ * forward + rightZ * strafe) * speed;
  const movingHoriz = forward !== 0 || strafe !== 0;
  const horizAlpha = 1 - Math.exp(-step / (movingHoriz ? WALK_ACCEL_S : WALK_BRAKE_S));
  state.vx += (wantedVx - state.vx) * horizAlpha;
  state.vz += (wantedVz - state.vz) * horizAlpha;
  if (!movingHoriz && Math.hypot(state.vx, state.vz) < 1e-3) {
    state.vx = 0;
    state.vz = 0;
  }

  let nextX = prevX + state.vx * step;
  let nextZ = prevZ + state.vz * step;

  const rise = clamp(finiteOr(input.rise, 0), -1, 1);
  const wanted = rise * CLIMB_SPEED_MPS;
  const alpha = 1 - Math.exp(-step / CLIMB_RESPONSE_S);
  state.climbMps += (wanted - state.climbMps) * alpha;
  state.heightAboveGround += state.climbMps * step;
  if (state.heightAboveGround < MIN_HEIGHT_ABOVE_GROUND_M) {
    state.heightAboveGround = MIN_HEIGHT_ABOVE_GROUND_M;
    if (state.climbMps < 0) state.climbMps = 0;
  }

  const rawGround = sampleGround(nextX, nextZ);
  state.groundY = followGround(state.groundY, rawGround, step);
  if (typeof rawGround === "number" && Number.isFinite(rawGround)) {
    state.groundY = Math.max(state.groundY, rawGround - 0.45);
  }

  if (buildings && buildings.length > 0) {
    const candidateY = state.groundY + state.heightAboveGround;
    const resolved = resolveBuildingCollision(
      { x: prevX, y: prevY, z: prevZ },
      { x: nextX, y: candidateY, z: nextZ },
      buildings
    );
    if (Math.abs(resolved.x - nextX) > 1e-6) state.vx = 0;
    if (Math.abs(resolved.z - nextZ) > 1e-6) state.vz = 0;
    nextX = resolved.x;
    nextZ = resolved.z;
    if (resolved.y > candidateY + 1e-6) {
      state.heightAboveGround = Math.max(
        MIN_HEIGHT_ABOVE_GROUND_M,
        resolved.y - state.groundY
      );
      if (state.climbMps < 0) state.climbMps = 0;
    }
    const postGround = sampleGround(nextX, nextZ);
    if (typeof postGround === "number" && Number.isFinite(postGround)) {
      state.groundY = Math.max(state.groundY, postGround - 0.45);
    }
  }

  state.x = nextX;
  state.z = nextZ;
}
