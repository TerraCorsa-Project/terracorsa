// SPDX-License-Identifier: AGPL-3.0-or-later

/**
 * The sky dome and the horizon of the 3D preview.
 *
 * The dome travels with the camera. Its gradient has to come from the direction inside the
 * sphere: reading the world position instead put the whole sky in the horizon band as soon as
 * the camera was kilometres from the origin (any long route), and the preview showed a huge
 * flat blue wall to one side.
 */

/** `.kn5` of the outer terrain ring: the horizon, up to several kilometres past the box. */
export const HORIZON_CHUNK_PREFIX = "terrain_far";

/** True for the `.kn5` that only carries the distant horizon ground. */
export function isHorizonChunk(chunk: string | undefined | null): boolean {
  return typeof chunk === "string" && chunk.startsWith(HORIZON_CHUNK_PREFIX);
}

export const SKY_VERTEX_SHADER = `
  varying vec3 vDir;
  void main() {
    vDir = position;
    vec4 wp = modelMatrix * vec4(position, 1.0);
    gl_Position = projectionMatrix * viewMatrix * wp;
  }
`;

export const SKY_FRAGMENT_SHADER = `
  uniform vec3 topColor;
  uniform vec3 horizonColor;
  uniform vec3 groundColor;
  varying vec3 vDir;
  void main() {
    float h = normalize(vDir).y;
    float t = pow(clamp(h, 0.0, 1.0), 0.55);
    vec3 sky = mix(horizonColor, topColor, t);
    // Below the horizon, where no terrain is left, the dome shows country haze, not sky.
    float below = smoothstep(0.0, 0.35, -h);
    gl_FragColor = vec4(mix(sky, groundColor, below), 1.0);
  }
`;

export type SkyTimeOfDay = "day" | "sunset" | "night";

export interface SkyColors {
  top: number;
  horizon: number;
  /** What the dome shows below the horizon: haze over the countryside. */
  ground: number;
}

export const SKY_COLORS: Record<SkyTimeOfDay, SkyColors> = {
  day: { top: 0x3a7bd5, horizon: 0xcbe2f7, ground: 0x9aa592 },
  sunset: { top: 0x383268, horizon: 0xf4976c, ground: 0x8a6a5a },
  night: { top: 0x050914, horizon: 0x162447, ground: 0x101a30 },
};

/**
 * Exponential fog density for the aerial view, scaled inversely with camera altitude so looking
 * down from high up keeps the terrain's real colours instead of washing the whole stage in blue.
 */
export function aerialFogDensity(
  cameraHeightM: number,
  baseDensity: number,
  minFactor = 0.12,
  referenceHeightM = 240
): number {
  if (!Number.isFinite(baseDensity) || baseDensity <= 0) return 0;
  if (!Number.isFinite(cameraHeightM)) return baseDensity;
  const height = Math.max(1, cameraHeightM);
  const scale = Math.max(minFactor, Math.min(1, referenceHeightM / height));
  return baseDensity * scale;
}

/** Mixes two 24-bit RGB colours linearly in channel space. */
function lerpRgbHex(a: number, b: number, t: number): number {
  const k = Math.max(0, Math.min(1, t));
  const ar = (a >> 16) & 0xff;
  const ag = (a >> 8) & 0xff;
  const ab = a & 0xff;
  const br = (b >> 16) & 0xff;
  const bg = (b >> 8) & 0xff;
  const bb = b & 0xff;
  const r = Math.round(ar + (br - ar) * k);
  const g = Math.round(ag + (bg - ag) * k);
  const bl = Math.round(ab + (bb - ab) * k);
  return (r << 16) | (g << 8) | bl;
}

/**
 * Atmospheric mist colour shared between the outer terrain edge fade and the horizon disc so
 * the distant terrain edge dissolves without a visible step or cliff.
 */
export function horizonHazeColorHex(tod: SkyTimeOfDay): number {
  const colors = SKY_COLORS[tod] ?? SKY_COLORS.day;
  return lerpRgbHex(colors.ground, colors.horizon, 0.58);
}

/** Width in metres of the outer terrain border that tapers and fades into the horizon haze. */
export function horizonEdgeMargin(spanX: number, spanZ: number): number {
  const minSpan = Math.min(
    Number.isFinite(spanX) ? Math.max(0, spanX) : 0,
    Number.isFinite(spanZ) ? Math.max(0, spanZ) : 0
  );
  if (minSpan <= 0) return 120;
  return Math.max(120, Math.min(1400, minSpan * 0.14));
}

export const HORIZON_DISC_VERTEX_SHADER = `
  varying vec2 vRadial;
  void main() {
    vRadial = position.xy;
    vec4 wp = modelMatrix * vec4(position, 1.0);
    gl_Position = projectionMatrix * viewMatrix * wp;
  }
`;

export const HORIZON_DISC_FRAGMENT_SHADER = `
  uniform vec3 groundHazeColor;
  uniform vec3 horizonColor;
  varying vec2 vRadial;
  void main() {
    float r = clamp(length(vRadial), 0.0, 1.0);
    float blend = smoothstep(0.22, 0.92, r);
    gl_FragColor = vec4(mix(groundHazeColor, horizonColor, blend), 1.0);
  }
`;
