// SPDX-License-Identifier: AGPL-3.0-or-later

// The floor of the 3D view. Inside the terrain it is the ground under the point; outside it is the
// height of the nearest border point, so the camera can leave the map without dropping into the
// void. Pure maths over a ground sampler, so the numbers can be pinned by the tests.

/** Horizontal extent in metres, the same ordering as the viewer's `xzBounds`. */
export interface GroundFootprint {
  minX: number;
  minZ: number;
  maxX: number;
  maxZ: number;
}

function finiteOr(value: number, fallback: number): number {
  return Number.isFinite(value) ? value : fallback;
}

/** Extent that covers every ground mesh of the scene, or null when there is no ground yet. */
export function unionFootprint(boxes: readonly GroundFootprint[]): GroundFootprint | null {
  let footprint: GroundFootprint | null = null;
  for (const box of boxes) {
    if (
      !Number.isFinite(box.minX) ||
      !Number.isFinite(box.minZ) ||
      !Number.isFinite(box.maxX) ||
      !Number.isFinite(box.maxZ)
    ) {
      continue;
    }
    footprint = footprint
      ? {
          minX: Math.min(footprint.minX, box.minX),
          minZ: Math.min(footprint.minZ, box.minZ),
          maxX: Math.max(footprint.maxX, box.maxX),
          maxZ: Math.max(footprint.maxZ, box.maxZ),
        }
      : { ...box };
  }
  return footprint;
}

/** The point of `footprint` closest to `(x, z)`: inside it is the point itself. */
export function nearestFootprintPoint(
  x: number,
  z: number,
  footprint: GroundFootprint | null | undefined
): [number, number] | null {
  if (!footprint) return null;
  return [
    Math.min(footprint.maxX, Math.max(footprint.minX, finiteOr(x, footprint.minX))),
    Math.min(footprint.maxZ, Math.max(footprint.minZ, finiteOr(z, footprint.minZ))),
  ];
}

/**
 * Ground height at `(x, z)`, or `fallbackY` when there is nothing to stand on.
 *
 * A point off the terrain uses the height of the nearest border point instead, so walking past the
 * edge keeps the camera on the map's last contour rather than in the air under it.
 */
export function groundFloorAt(
  x: number,
  z: number,
  sampleGround: (x: number, z: number) => number | null,
  footprint: GroundFootprint | null | undefined,
  fallbackY = 0
): number {
  const own = sampleGround(x, z);
  if (typeof own === "number" && Number.isFinite(own)) return own;

  const edge = nearestFootprintPoint(x, z, footprint);
  if (edge) {
    const atEdge = sampleGround(edge[0], edge[1]);
    if (typeof atEdge === "number" && Number.isFinite(atEdge)) return atEdge;
  }
  return finiteOr(fallbackY, 0);
}
