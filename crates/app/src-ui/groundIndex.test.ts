// SPDX-License-Identifier: AGPL-3.0-or-later

import { describe, expect, test } from "bun:test";

import { GroundTriangleIndex } from "./groundIndex";

/** Cuadrado plano de 10 x 10 m a la altura `y`, como dos triángulos. */
function flatQuad(y: number): { positions: Float32Array; indices: Uint32Array } {
  return {
    positions: new Float32Array([0, y, 0, 10, y, 0, 10, y, 10, 0, y, 0, 10, y, 10, 0, y, 10]),
    indices: new Uint32Array([0, 1, 2, 3, 4, 5]),
  };
}

/** Altura del triángulo que cubre el punto, recorriendo todas las caras: la respuesta del rayo. */
function bruteForceHeight(
  positions: Float32Array,
  indices: Uint32Array,
  x: number,
  z: number
): number | null {
  let best: number | null = null;
  for (let t = 0; t < indices.length / 3; t++) {
    const a = indices[t * 3] * 3;
    const b = indices[t * 3 + 1] * 3;
    const c = indices[t * 3 + 2] * 3;
    const ax = positions[a];
    const az = positions[a + 2];
    const bx = positions[b];
    const bz = positions[b + 2];
    const cx = positions[c];
    const cz = positions[c + 2];
    const denominator = (bz - cz) * (ax - cx) + (cx - bx) * (az - cz);
    if (denominator === 0) continue;
    const wa = ((bz - cz) * (x - cx) + (cx - bx) * (z - cz)) / denominator;
    const wb = ((cz - az) * (x - cx) + (ax - cx) * (z - cz)) / denominator;
    const wc = 1 - wa - wb;
    if (wa < -1e-6 || wb < -1e-6 || wc < -1e-6) continue;
    const height = wa * positions[a + 1] + wb * positions[b + 1] + wc * positions[c + 1];
    if (best === null || height > best) best = height;
  }
  return best;
}

describe("ground triangle index", () => {
  test("a flat quad answers with its height inside and null outside", () => {
    const { positions, indices } = flatQuad(3);
    const index = GroundTriangleIndex.build(positions, indices, 2);
    expect(index.heightAt(5, 5)).toBeCloseTo(3, 5);
    expect(index.heightAt(0.01, 0.01)).toBeCloseTo(3, 5);
    expect(index.heightAt(9.99, 0.01)).toBeCloseTo(3, 5);
    expect(index.heightAt(-1, 5)).toBeNull();
    expect(index.heightAt(5, 20)).toBeNull();
    expect(index.info.triangles).toBe(2);
  });

  test("a sloped face gives the interpolated height, not a step", () => {
    const positions = new Float32Array([
      0, 0, 0,
      10, 5, 0,
      0, 10, 10,
    ]);
    const index = GroundTriangleIndex.build(positions, new Uint32Array([0, 1, 2]), 4);
    expect(index.heightAt(0, 0)).toBeCloseTo(0, 5);
    expect(index.heightAt(5, 0)).toBeCloseTo(2.5, 5);
    expect(index.heightAt(0, 5)).toBeCloseTo(5, 5);
    expect(index.heightAt(5, 5)).toBeCloseTo(7.5, 5);
  });

  test("the highest surface wins, like the ray that came from above", () => {
    const ground = flatQuad(0);
    const deck = {
      positions: new Float32Array([2, 5, 2, 4, 5, 2, 4, 5, 4, 2, 5, 2, 4, 5, 4, 2, 5, 4]),
      indices: new Uint32Array([0, 1, 2, 3, 4, 5]),
    };
    const positions = new Float32Array([...ground.positions, ...deck.positions]);
    const indices = new Uint32Array([...ground.indices, ...deck.indices.map((i) => i + 6)]);
    const index = GroundTriangleIndex.build(positions, indices, 1);
    expect(index.heightAt(3, 3)).toBeCloseTo(5, 5);
    expect(index.heightAt(1, 1)).toBeCloseTo(0, 5);
  });

  test("a huge triangle that cannot fit in one cell is still found anywhere under it", () => {
    const positions = new Float32Array([
      -500, 7, -500,
      500, 7, -500,
      0, 7, 500,
    ]);
    const index = GroundTriangleIndex.build(positions, new Uint32Array([0, 1, 2]), 1);
    expect(index.info.largeTriangles).toBe(1);
    expect(index.heightAt(-400, -400)).toBeCloseTo(7, 5);
    expect(index.heightAt(0, 300)).toBeCloseTo(7, 5);
    expect(index.heightAt(400, 400)).toBeNull();
  });

  test("it answers exactly what testing every triangle answers", () => {
    // Campo de 40 x 40 vértices con relieve suave y una loma: 3 042 triángulos.
    const side = 40;
    const step = 5;
    const positions = new Float32Array(side * side * 3);
    for (let row = 0; row < side; row++) {
      for (let col = 0; col < side; col++) {
        const i = (row * side + col) * 3;
        const x = col * step;
        const z = row * step;
        positions[i] = x;
        positions[i + 1] = 20 * Math.sin(x / 60) + 10 * Math.cos(z / 45) + x * 0.02;
        positions[i + 2] = z;
      }
    }
    const indices: number[] = [];
    for (let row = 0; row < side - 1; row++) {
      for (let col = 0; col < side - 1; col++) {
        const a = row * side + col;
        const b = a + 1;
        const c = a + side;
        const d = c + 1;
        indices.push(a, b, d, a, d, c);
      }
    }
    const indexArray = new Uint32Array(indices);
    const index = GroundTriangleIndex.build(positions, indexArray, 8);
    expect(index.info.triangles).toBe(indices.length / 3);

    // Puntos dentro, en los bordes de celda y fuera del campo.
    let compared = 0;
    let mismatches = 0;
    let seed = 12345;
    const next = () => {
      seed = (seed * 1103515245 + 12345) & 0x7fffffff;
      return seed / 0x7fffffff;
    };
    for (let n = 0; n < 400; n++) {
      const x = next() * (side * step + 20) - 10;
      const z = next() * (side * step + 20) - 10;
      const fast = index.heightAt(x, z);
      const slow = bruteForceHeight(positions, indexArray, x, z);
      compared += 1;
      if (fast === null && slow === null) continue;
      if (fast === null || slow === null || Math.abs(fast - slow) > 1e-4) mismatches += 1;
    }
    expect(compared).toBe(400);
    expect(mismatches).toBe(0);
  });
});
