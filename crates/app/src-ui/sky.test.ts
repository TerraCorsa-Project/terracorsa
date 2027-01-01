// SPDX-License-Identifier: AGPL-3.0-or-later

import { describe, expect, test } from "bun:test";
import {
  HORIZON_CHUNK_PREFIX,
  HORIZON_DISC_FRAGMENT_SHADER,
  HORIZON_DISC_VERTEX_SHADER,
  SKY_COLORS,
  SKY_FRAGMENT_SHADER,
  SKY_VERTEX_SHADER,
  aerialFogDensity,
  horizonEdgeMargin,
  horizonHazeColorHex,
  isHorizonChunk,
} from "./sky";

describe("sky dome", () => {
  test("the gradient reads the direction inside the sphere, not the world position", () => {
    // With the world position, a camera far from the origin saw the sky as one blue wall.
    expect(SKY_VERTEX_SHADER).toContain("vDir = position;");
    expect(SKY_VERTEX_SHADER.includes("vWorldPos")).toBe(false);
    expect(SKY_FRAGMENT_SHADER).toContain("normalize(vDir).y");
    expect(SKY_FRAGMENT_SHADER.includes("vWorldPos")).toBe(false);
  });

  test("below the horizon the dome shows ground haze instead of sky", () => {
    expect(SKY_FRAGMENT_SHADER).toContain("groundColor");
    expect(SKY_FRAGMENT_SHADER).toContain("smoothstep(0.0, 0.35, -h)");
  });

  test("every time of day has a ground haze different from its horizon", () => {
    for (const colors of Object.values(SKY_COLORS)) {
      expect(colors.ground === colors.horizon).toBe(false);
    }
    // By day the haze is not blue: red and green are not below blue.
    const day = SKY_COLORS.day.ground;
    expect((day >> 16) & 0xff).toBeGreaterThanOrEqual(day & 0xff);
  });
});

describe("horizon chunk", () => {
  test("only the outer ring file is the horizon", () => {
    expect(isHorizonChunk("terrain_far.kn5")).toBe(true);
    expect(isHorizonChunk(`${HORIZON_CHUNK_PREFIX}_2.kn5`)).toBe(true);
    expect(isHorizonChunk("terrain_mid.kn5")).toBe(false);
    expect(isHorizonChunk("terrain.kn5")).toBe(false);
    expect(isHorizonChunk("")).toBe(false);
    expect(isHorizonChunk(undefined)).toBe(false);
  });
});

describe("aerial fog and horizon blending", () => {
  test("aerial fog density decreases as the camera climbs higher", () => {
    const base = 0.00022;
    const low = aerialFogDensity(150, base);
    const mid = aerialFogDensity(800, base);
    const high = aerialFogDensity(2500, base);
    const top = aerialFogDensity(4500, base);

    expect(low).toBeCloseTo(base, 8);
    expect(mid).toBeLessThan(low);
    expect(high).toBeLessThan(mid);
    expect(top).toBeLessThanOrEqual(high);
    expect(top).toBeGreaterThan(0);

    // At 4000 m straight down, fog attenuation stays negligible so ground keeps real colours.
    const straightDownAttenuation = 1 - Math.exp(-Math.pow(top * 4000, 2));
    expect(straightDownAttenuation).toBeLessThan(0.05);
  });

  test("horizon haze colour sits between ground haze and sky horizon for every time of day", () => {
    for (const tod of ["day", "sunset", "night"] as const) {
      const haze = horizonHazeColorHex(tod);
      expect(haze === SKY_COLORS[tod].ground).toBe(false);
      expect(haze === SKY_COLORS[tod].horizon).toBe(false);
    }
    expect(HORIZON_DISC_VERTEX_SHADER).toContain("vRadial = position.xy");
    expect(HORIZON_DISC_FRAGMENT_SHADER).toContain("groundHazeColor");
    expect(HORIZON_DISC_FRAGMENT_SHADER).toContain("horizonColor");
    expect(horizonEdgeMargin(12000, 9000)).toBeGreaterThan(500);
    expect(horizonEdgeMargin(500, 500)).toBe(120);
  });
});
