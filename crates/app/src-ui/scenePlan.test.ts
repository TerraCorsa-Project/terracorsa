// SPDX-License-Identifier: AGPL-3.0-or-later

import { describe, expect, test } from "bun:test";

import {
  LOD_SECTOR_M,
  RENDER_SECTOR_M,
  cameraMoved,
  cullDistanceForFog,
  distanceToSphere,
  meshSectorKey,
  planBudget,
  planSceneGroups,
} from "./scenePlan";
import type { PreviewMesh } from "./types";

interface SyntheticMesh {
  name: string;
  material: string;
  chunk: string;
  centerX: number;
  centerZ: number;
  triangles: number;
  lodIn?: number;
  lodOut?: number;
}

/**
 * Monta el búfer de la vista previa y el manifiesto como los manda el servidor: cada malla con
 * sus posiciones, normales, UV e índices en su trozo del búfer binario.
 *
 * Cada malla sintética es un cuadrado plano de dos triángulos por cada triángulo pedido, colocado
 * en el centro que se le diga, para que el sector salga donde toca.
 */
function syntheticScene(meshes: SyntheticMesh[]): {
  buffers: ArrayBuffer;
  meshes: PreviewMesh[];
} {
  const chunks: number[] = [];
  const totalBytes = meshes.reduce(
    (acc, m) => acc + m.triangles * 3 * (3 + 3 + 2) * 4 + m.triangles * 3 * 4,
    0
  );
  const buffer = new ArrayBuffer(totalBytes);
  const view = new Uint8Array(buffer);
  let cursor = 0;
  const previewMeshes: PreviewMesh[] = [];
  for (const mesh of meshes) {
    const vertexCount = mesh.triangles * 3;
    const positions = new Float32Array(vertexCount * 3);
    for (let triangle = 0; triangle < mesh.triangles; triangle++) {
      const side = 2;
      const baseX = mesh.centerX + triangle * side;
      const baseZ = mesh.centerZ;
      const x0 = baseX;
      const x1 = baseX + side;
      const z0 = baseZ;
      const z1 = baseZ + side;
      positions.set(
        [x0, 0, z0, x1, 0, z0, x1, 0, z1],
        triangle * 9
      );
    }
    const positionByteOffset = cursor;
    view.set(new Uint8Array(positions.buffer), cursor);
    cursor += positions.byteLength;
    const normalByteOffset = cursor;
    cursor += vertexCount * 3 * 4;
    const uvByteOffset = cursor;
    cursor += vertexCount * 2 * 4;
    const indexByteOffset = cursor;
    const indices = new Uint32Array(vertexCount);
    for (let i = 0; i < vertexCount; i++) indices[i] = i;
    view.set(new Uint8Array(indices.buffer), cursor);
    cursor += indices.byteLength;
    chunks.push(vertexCount);
    previewMeshes.push({
      name: mesh.name,
      chunk: mesh.chunk,
      material: mesh.material,
      vertex_count: vertexCount,
      index_count: vertexCount,
      position_byte_offset: positionByteOffset,
      normal_byte_offset: normalByteOffset,
      uv_byte_offset: uvByteOffset,
      index_byte_offset: indexByteOffset,
      lod_in: mesh.lodIn ?? 0,
      lod_out: mesh.lodOut ?? 0,
    });
  }
  return { buffers: buffer, meshes: previewMeshes };
}

function triangleTotal(meshes: readonly PreviewMesh[]): number {
  return meshes.reduce((acc, mesh) => acc + Math.floor(mesh.index_count / 3), 0);
}

describe("scene plan", () => {
  test("merging a material into one call keeps every triangle and every material", () => {
    const scene = syntheticScene([
      { name: "a1", material: "mat_facade", chunk: "track.kn5", centerX: 0, centerZ: 0, triangles: 3 },
      { name: "a2", material: "mat_facade", chunk: "track.kn5", centerX: 10, centerZ: 10, triangles: 5 },
      { name: "b1", material: "mat_roof", chunk: "track.kn5", centerX: 0, centerZ: 0, triangles: 2 },
      { name: "c1", material: "mat_grass", chunk: "terrain_mid.kn5", centerX: 400, centerZ: 400, triangles: 7 },
    ]);
    const groups = planSceneGroups(scene.meshes, scene.buffers, {
      sectorM: RENDER_SECTOR_M,
      lodSectorM: LOD_SECTOR_M,
    });
    const budget = planBudget(groups, scene.meshes.length);

    expect(budget.triangles).toBe(triangleTotal(scene.meshes));
    expect(budget.triangles).toBe(17);
    expect(budget.materials).toEqual(["mat_facade", "mat_roof", "mat_grass"]);
    expect(budget.chunks).toEqual(["track.kn5", "terrain_mid.kn5"]);
    expect(budget.skippedMeshes).toBe(0);

    // Todas las mallas caen en un grupo y en uno solo: no se duplica ni se pierde geometría.
    const counted = groups.reduce((acc, group) => acc + group.meshes.length, 0);
    expect(counted).toBe(scene.meshes.length);

    // Las dos fachadas de la misma manzana van juntas: una llamada en vez de dos.
    const facade = groups.filter((group) => group.material === "mat_facade");
    expect(facade.length).toBe(1);
    expect(facade[0].meshes.length).toBe(2);
    expect(budget.drawCalls).toBeLessThan(scene.meshes.length);
  });

  test("meshes of the same material in different sectors stay apart so the frustum can drop them", () => {
    const scene = syntheticScene([
      { name: "n", material: "mat_facade", chunk: "track.kn5", centerX: 0, centerZ: 0, triangles: 1 },
      {
        name: "far",
        material: "mat_facade",
        chunk: "track.kn5",
        centerX: 5000,
        centerZ: 0,
        triangles: 1,
      },
    ]);
    const split = planSceneGroups(scene.meshes, scene.buffers, { sectorM: 1000, lodSectorM: 200 });
    expect(split.length).toBe(2);

    // Con un sector mayor que la escena entera vuelven a ser una sola llamada.
    const joined = planSceneGroups(scene.meshes, scene.buffers, {
      sectorM: 100000,
      lodSectorM: 100000,
    });
    expect(joined.length).toBe(1);
    expect(planBudget(joined).triangles).toBe(planBudget(split).triangles);
  });

  test("trees keep their distance windows and never merge two LOD tiers", () => {
    const scene = syntheticScene([
      {
        name: "TREE_lod0",
        material: "mat_tree",
        chunk: "track.kn5",
        centerX: 0,
        centerZ: 0,
        triangles: 4,
        lodOut: 260,
      },
      {
        name: "TREE_lod1",
        material: "mat_tree",
        chunk: "track.kn5",
        centerX: 0,
        centerZ: 0,
        triangles: 4,
        lodIn: 240,
        lodOut: 2500,
      },
      {
        name: "TREE_lod0b",
        material: "mat_tree",
        chunk: "track.kn5",
        centerX: 30,
        centerZ: 0,
        triangles: 4,
        lodOut: 260,
      },
    ]);
    const groups = planSceneGroups(scene.meshes, scene.buffers, {
      sectorM: RENDER_SECTOR_M,
      lodSectorM: LOD_SECTOR_M,
    });
    expect(groups.length).toBe(2);
    const lod0 = groups.find((group) => group.lodIn === 0 && group.lodOut === 260);
    expect(lod0?.meshes.length).toBe(2);
    const lod1 = groups.find((group) => group.lodIn === 240);
    expect(lod1?.meshes.length).toBe(1);
    expect(lod1?.lodOut).toBe(2500);
    expect(planBudget(groups).triangles).toBe(12);
  });

  test("meshes without geometry are skipped instead of adding an empty call", () => {
    const scene = syntheticScene([
      { name: "ok", material: "mat_roof", chunk: "a.kn5", centerX: 0, centerZ: 0, triangles: 1 },
    ]);
    const empty: PreviewMesh = { ...scene.meshes[0], name: "empty", index_count: 0 };
    const groups = planSceneGroups([...scene.meshes, empty], scene.buffers, {});
    const budget = planBudget(groups, 2);
    expect(budget.drawCalls).toBe(1);
    expect(budget.skippedMeshes).toBe(1);
  });

  test("the sector of a mesh is the centre of its box, rounded to the sector", () => {
    const scene = syntheticScene([
      { name: "a", material: "mat_roof", chunk: "a.kn5", centerX: 0, centerZ: 0, triangles: 4 },
    ]);
    // Cuatro cuadrados seguidos desde (0,0) hasta (8,2): el centro de la caja cae en (3,0).
    expect(meshSectorKey(scene.buffers, scene.meshes[0], 1000)).toBe("0,0");
    expect(meshSectorKey(scene.buffers, scene.meshes[0], 4)).toBe("0,0");
    expect(meshSectorKey(scene.buffers, scene.meshes[0], 2.5)).toBe("1,0");
    expect(meshSectorKey(scene.buffers, scene.meshes[0], 1)).toBe("3,0");
  });
});

describe("distance culling behind the fog", () => {
  test("the cut follows the fog: street and aerial distances differ", () => {
    const street = cullDistanceForFog(0.0012);
    const aerial = cullDistanceForFog(0.00022);
    const highAerial = cullDistanceForFog(0.00022 * 0.12);
    expect(street).toBeGreaterThan(1000);
    expect(street).toBeLessThan(2500);
    expect(aerial).toBeGreaterThan(8000);
    expect(aerial).toBeLessThan(12000);
    expect(highAerial).toBe(20000);
    // Sin niebla no hay nada que tapar: se queda el tope.
    expect(cullDistanceForFog(0)).toBe(20000);
    expect(cullDistanceForFog(Number.NaN)).toBe(20000);
  });

  test("at the cut the fog has already eaten the scene", () => {
    const density = 0.00022;
    const cut = cullDistanceForFog(density);
    const fog = 1 - Math.exp(-((cut * density) ** 2));
    expect(fog).toBeGreaterThan(0.98);
  });

  test("a sphere behind the cut is outside and one in front is not", () => {
    const density = 0.0012;
    const cut = cullDistanceForFog(density);
    expect(distanceToSphere(0, 0, 0, 0, 0, cut + 50, 10)).toBeGreaterThan(cut);
    expect(distanceToSphere(0, 0, 0, 0, 0, cut - 200, 10)).toBeLessThan(cut);
    // Un objeto que envuelve la cámara está a distancia cero, no detrás.
    expect(distanceToSphere(0, 0, 0, 0, 0, 0, 500)).toBe(0);
  });

  test("the distance pass is skipped while the camera barely moves", () => {
    const at = (x: number, y: number, z: number) => ({ x, y, z });
    expect(cameraMoved(null, at(0, 0, 0))).toBe(true);
    expect(cameraMoved(at(0, 0, 0), at(0.5, 0, 0))).toBe(false);
    expect(cameraMoved(at(0, 0, 0), at(0, 0, 0.4))).toBe(false);
    expect(cameraMoved(at(0, 0, 0), at(2.5, 0, 0))).toBe(true);
    expect(cameraMoved(at(0, 0, 0), at(0, 3, 0), 5)).toBe(false);
  });
});
