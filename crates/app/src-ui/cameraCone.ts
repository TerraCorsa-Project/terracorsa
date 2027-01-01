// SPDX-License-Identifier: AGPL-3.0-or-later

// Where the 3D camera stands and where it looks, drawn on the 2D map: the pegman of a street view.
// Pure maths (scene metres -> lat/lon and a wedge polygon), no Leaflet and no DOM, so every number
// here is pinned by the tests. The viewer hands in the camera pose of a frame, the map only paints
// what comes out.

import type { CameraMode, LatLon } from "./types";

/** Where the scene origin sits on the Earth and how many metres a degree spans there. */
export interface CameraConeOrigin {
  originLat: number;
  originLon: number;
  metersPerDegLat: number;
  metersPerDegLon: number;
}

/** What the viewer already knows about the camera at the end of a frame. */
export interface CameraConeFrame {
  /** Camera position in scene metres; it is the look origin in every mode. */
  x: number;
  z: number;
  /** Heading of the orbit camera (aerial view). */
  aerialYawRad: number;
  /** Heading of the street camera; the two are only equal by chance. */
  streetYawRad: number;
  /** Metres from the street camera to the ground under it. */
  streetHeightAboveGroundM: number;
  /** Metres from the aerial camera to its focus: the orbit's own idea of "close". */
  orbitDistanceM: number;
  /** Vertical field of view the renderer is using this frame, in degrees. */
  fovDeg: number;
  /** Canvas width over height; turns the vertical field of view into a horizontal one. */
  aspect: number;
}

/** The camera reduced to what the 2D map needs, in scene metres. */
export interface CameraConePose {
  x: number;
  z: number;
  /** Heading around the vertical axis: 0 looks north (-z), as in the viewer. */
  yawRad: number;
  fovDeg: number;
  aspect: number;
  /** Metres from the camera to the ground (street) or to its focus (aerial view). */
  heightAboveGroundM: number;
}

/** Where the camera is, which way it looks and how wide, on the map. */
export interface CameraConeView {
  lat: number;
  lon: number;
  /** Compass bearing of the view: 0 north, 90 east. */
  headingDeg: number;
  /** Half the horizontal field of view: the wedge opens `headingDeg ± halfAngleDeg`. */
  halfAngleDeg: number;
  /** How far the wedge reaches, in metres. */
  lengthM: number;
}

/** Everything the 2D map paints for one camera pose. */
export interface CameraConeShape {
  view: CameraConeView;
  /** Apex at the camera, then the arc of the horizontal field of view. */
  polygon: LatLon[];
  /** Changes only when the drawing would change; a repeat means the redraw can be skipped. */
  key: string;
}

/** Shortest wedge that still reads as a direction on a map zoomed to a village. */
export const CONE_LENGTH_MIN_M = 150;
/** Longest wedge, so a camera high above the area does not cover it whole. */
export const CONE_LENGTH_MAX_M = 300;
/** Metres of reach per metre of camera height (or of orbit distance): closer view, shorter cone. */
export const CONE_LENGTH_PER_M = 1.6;
/** Segments of the arc across the opening angle: enough to look round at map zoom levels. */
export const CONE_ARC_STEPS = 18;
/** The map is redrawn at ~12 Hz while the camera flies, never per rendered frame. */
export const CAMERA_CONE_INTERVAL_MS = 80;
/** Field of view used only when the caller hands in a broken one. */
const FALLBACK_FOV_DEG = 60;

function isNumber(value: number): boolean {
  return Number.isFinite(value);
}

function wrapDeg(deg: number): number {
  return ((deg % 360) + 360) % 360;
}

/** Compass bearing of a camera heading, from the viewer's yaw (0 looks north, towards -z). */
export function headingDegFromYaw(yawRad: number): number {
  if (!isNumber(yawRad)) return 0;
  return wrapDeg((-yawRad * 180) / Math.PI);
}

/** Horizontal field of view of the frustum, from the vertical one and the canvas aspect. */
export function horizontalFovDeg(fovDeg: number, aspect: number): number {
  const fov =
    isNumber(fovDeg) && fovDeg > 0 && fovDeg < 180 ? fovDeg : FALLBACK_FOV_DEG;
  const width = isNumber(aspect) && aspect > 0 ? aspect : 1;
  const half = Math.atan(Math.tan((fov * Math.PI) / 360) * width);
  return (2 * half * 180) / Math.PI;
}

/**
 * How far the wedge reaches. It grows with the camera height (an aerial view of 200 m points
 * proudly) and bottoms out at street level, where a 300 m cone would sprawl over the whole map.
 */
export function coneLengthM(heightAboveGroundM: number): number {
  const height = isNumber(heightAboveGroundM) && heightAboveGroundM > 0 ? heightAboveGroundM : 0;
  return Math.min(
    CONE_LENGTH_MAX_M,
    Math.max(CONE_LENGTH_MIN_M, height * CONE_LENGTH_PER_M)
  );
}

/** Scene metres to lat/lon, the same linear mapping the viewer uses for "Caer aquí". */
export function sceneToLatLon(x: number, z: number, origin: CameraConeOrigin): LatLon {
  return [
    origin.originLat - z / origin.metersPerDegLat,
    origin.originLon + x / origin.metersPerDegLon,
  ];
}

/** `distanceM` from `from` along a compass bearing, in degrees of latitude and longitude. */
export function offsetLatLon(
  from: LatLon,
  bearingDeg: number,
  distanceM: number,
  origin: CameraConeOrigin
): LatLon {
  const bearing = (bearingDeg * Math.PI) / 180;
  const north = Math.cos(bearing) * distanceM;
  const east = Math.sin(bearing) * distanceM;
  return [
    from[0] + north / origin.metersPerDegLat,
    from[1] + east / origin.metersPerDegLon,
  ];
}

/** Origin of the scene the map draws, from the preview payload. */
export function coneOrigin(preview: {
  origin_lat: number;
  origin_lon: number;
  meters_per_deg_lat: number;
  meters_per_deg_lon: number;
}): CameraConeOrigin {
  return {
    originLat: preview.origin_lat,
    originLon: preview.origin_lon,
    metersPerDegLat: preview.meters_per_deg_lat,
    metersPerDegLon: preview.meters_per_deg_lon,
  };
}

/** The pose of the active camera mode: the orbit and the street camera keep separate yaws. */
export function cameraConePose(mode: CameraMode, frame: CameraConeFrame): CameraConePose {
  const street = mode === "street";
  return {
    x: frame.x,
    z: frame.z,
    yawRad: street ? frame.streetYawRad : frame.aerialYawRad,
    fovDeg: frame.fovDeg,
    aspect: frame.aspect,
    heightAboveGroundM: street ? frame.streetHeightAboveGroundM : frame.orbitDistanceM,
  };
}

/** The camera on the Earth: position, heading, opening angle and reach. Null when unusable. */
export function cameraConeView(
  pose: CameraConePose,
  origin: CameraConeOrigin
): CameraConeView | null {
  if (!isNumber(pose.x) || !isNumber(pose.z) || !isNumber(pose.yawRad)) return null;
  if (
    !isNumber(origin.originLat) ||
    !isNumber(origin.originLon) ||
    !(origin.metersPerDegLat > 0) ||
    !(origin.metersPerDegLon > 0)
  ) {
    return null;
  }
  const [lat, lon] = sceneToLatLon(pose.x, pose.z, origin);
  return {
    lat,
    lon,
    headingDeg: headingDegFromYaw(pose.yawRad),
    halfAngleDeg: horizontalFovDeg(pose.fovDeg, pose.aspect) / 2,
    lengthM: coneLengthM(pose.heightAboveGroundM),
  };
}

/** Wedge polygon: apex at the camera, then the arc of the horizontal field of view. */
export function conePolygon(
  view: CameraConeView,
  origin: CameraConeOrigin,
  steps = CONE_ARC_STEPS
): LatLon[] {
  const count = isNumber(steps) ? Math.max(2, Math.floor(steps)) : CONE_ARC_STEPS;
  const apex: LatLon = [view.lat, view.lon];
  const start = view.headingDeg - view.halfAngleDeg;
  const span = view.halfAngleDeg * 2;
  const points: LatLon[] = [apex];
  for (let i = 0; i <= count; i++) {
    points.push(offsetLatLon(apex, start + (span * i) / count, view.lengthM, origin));
  }
  return points;
}

/** Stable key of what the wedge looks like: a repeat means the map can skip the redraw. */
export function coneViewKey(view: CameraConeView): string {
  return [
    view.lat.toFixed(5),
    view.lon.toFixed(5),
    view.headingDeg.toFixed(2),
    view.halfAngleDeg.toFixed(2),
    view.lengthM.toFixed(1),
  ].join(",");
}

/** The whole drawing for one frame of the 3D view, or null when there is nothing to draw. */
export function cameraCone(
  mode: CameraMode,
  frame: CameraConeFrame,
  origin: CameraConeOrigin
): CameraConeShape | null {
  const view = cameraConeView(cameraConePose(mode, frame), origin);
  if (!view) return null;
  return { view, polygon: conePolygon(view, origin), key: coneViewKey(view) };
}
