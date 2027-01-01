// SPDX-License-Identifier: AGPL-3.0-or-later
//
// Medida del presupuesto de la vista previa sin abrir la ventana.
//
// Uso (desde `crates/app`, con las cifras de una escena real ya volcadas a disco):
//
//   bun run scripts/scene-budget.ts <carpeta>
//
// donde <carpeta> tiene:
//   - `preview.json`: el manifiesto de la vista previa (`PreviewData`, el que devuelve la CLI con
//     `--dump-preview` en una medición o la app en `POST /api/preview`);
//   - `scene.bin`: el búfer de `/api/preview/scene.bin`;
//   - `textures.json` (opcional): `[{name, bytes}]` de las texturas servidas.
//
// Con eso y el mismo reparto que hace el visor (`src-ui/scenePlan.ts`) cuenta las llamadas de
// dibujo, los triángulos, los materiales y las texturas de la escena; y, para varias cámaras de
// verdad, cuánto de eso entra en el frustum y cuánto descarta la niebla. También mide lo que
// cuesta cada muestra de suelo con el `Raycaster` de three —lo que el visor hacía por fotograma a
// pie de carretera— y con la rejilla de `src-ui/groundIndex.ts`, y comprueba que las dos
// respuestas coinciden.

import * as THREE from "three";

import { GroundTriangleIndex } from "../src-ui/groundIndex";
import {
  LOD_SECTOR_M,
  RENDER_SECTOR_M,
  cullDistanceForFog,
  distanceToSphere,
  planBudget,
  planSceneGroups,
} from "../src-ui/scenePlan";
import type { PreviewMesh } from "../src-ui/types";
import { isGroundMaterial } from "../src-ui/viewerInput";

const dir = process.argv[2] ?? ".";
const buffers: ArrayBuffer = await Bun.file(`${dir}/scene.bin`).arrayBuffer();
const preview = JSON.parse(await Bun.file(`${dir}/preview.json`).text());
const meshes: PreviewMesh[] = preview.meshes ?? [];
const spline: Array<{ pos: [number, number, number] }> = preview.ai_spline ?? [];

function fmt(n: number): string {
  return Math.round(n).toLocaleString("es-ES");
}

function mb(bytes: number): string {
  return `${(bytes / 1048576).toFixed(1)} MB`;
}

console.log(`Mallas del manifiesto:  ${fmt(meshes.length)}`);
console.log(`Materiales:             ${fmt((preview.materials ?? []).length)}`);
console.log(`Texturas:               ${fmt((preview.textures ?? []).length)}`);
console.log(`Búfer de vértices:      ${mb(buffers.byteLength)}`);
console.log(`Servido por HTTP:       ${mb(preview.scene_bytes ?? 0)}`);
console.log(
  `Triángulos del .kn5:    ${fmt(
    meshes.reduce((acc, mesh) => acc + Math.floor(mesh.index_count / 3), 0)
  )}`
);

const textureFile = Bun.file(`${dir}/textures.json`);
if (await textureFile.exists()) {
  const textures: Array<{ name: string; bytes: number }> = await textureFile.json();
  const total = textures.reduce((acc, texture) => acc + texture.bytes, 0);
  const largest = [...textures].sort((a, b) => b.bytes - a.bytes).slice(0, 3);
  console.log(
    `PNG de las texturas:    ${mb(total)} (${fmt(textures.length)} ficheros; los mayores: ${largest
      .map((texture) => `${texture.name} ${(texture.bytes / 1024).toFixed(0)} KB`)
      .join(", ")})`
  );
}

// --- Reparto en grupos de dibujo ------------------------------------------------------------
interface Policy {
  label: string;
  sectorM: number;
  lodSectorM: number;
}

const policies: Policy[] = [
  { label: "antes (sector 650 / lod 200)", sectorM: 650, lodSectorM: 200 },
  { label: "sector 1100 / lod 200", sectorM: 1100, lodSectorM: 200 },
  { label: "sector 1100 / lod 300", sectorM: 1100, lodSectorM: 300 },
  { label: "sector 1100 / lod 500", sectorM: 1100, lodSectorM: 500 },
  { label: "sector 1400 / lod 200", sectorM: 1400, lodSectorM: 200 },
  { label: "sector 2000 / lod 400", sectorM: 2000, lodSectorM: 400 },
];

interface Planned {
  policy: Policy;
  groups: ReturnType<typeof planSceneGroups>;
  budget: ReturnType<typeof planBudget>;
  bounds: Map<string, { center: THREE.Vector3; radius: number }>;
}

const plans: Planned[] = policies.map((policy) => {
  const groups = planSceneGroups(meshes, buffers, {
    sectorM: policy.sectorM,
    lodSectorM: policy.lodSectorM,
  });
  return {
    policy,
    groups,
    budget: planBudget(groups, meshes.length),
    bounds: new Map(),
  };
});

const trianglesReference = plans[0].budget.triangles;
console.log("\n== Grupos de dibujo (una llamada por grupo) ==");
for (const plan of plans) {
  const budget = plan.budget;
  const sameTriangles = budget.triangles === trianglesReference ? "" : "  ¡TRIÁNGULOS DISTINTOS!";
  console.log(
    `${plan.policy.label.padEnd(32)} llamadas ${fmt(budget.drawCalls).padStart(6)} · ` +
      `tri ${fmt(budget.triangles).padStart(10)}${sameTriangles} · ` +
      `materiales ${fmt(budget.materials.length)}`
  );
}

// Las losetas de foto aérea llevan un material por tesela: son llamadas que no se pueden juntar.
const terrainMaterials = plans[0].budget.materials.filter((name) => name.startsWith("terrain_"));
console.log(
  `  de esas llamadas, ${fmt(terrainMaterials.length)} son losetas de foto aérea (un material por tesela)`
);

// --- Qué se llega a dibujar desde cámaras de verdad ------------------------------------------
function groupBounds(plan: Planned, group: Planned["groups"][number]): {
  center: THREE.Vector3;
  radius: number;
} {
  const cached = plan.bounds.get(group.key);
  if (cached) return cached;
  let minX = Infinity;
  let minY = Infinity;
  let minZ = Infinity;
  let maxX = -Infinity;
  let maxY = -Infinity;
  let maxZ = -Infinity;
  for (const mesh of group.meshes) {
    const positions = new Float32Array(
      buffers,
      mesh.position_byte_offset,
      mesh.vertex_count * 3
    );
    for (let i = 0; i < positions.length; i += 3) {
      const x = positions[i];
      const y = positions[i + 1];
      const z = positions[i + 2];
      if (x < minX) minX = x;
      if (y < minY) minY = y;
      if (z < minZ) minZ = z;
      if (x > maxX) maxX = x;
      if (y > maxY) maxY = y;
      if (z > maxZ) maxZ = z;
    }
  }
  const center = new THREE.Vector3((minX + maxX) / 2, (minY + maxY) / 2, (minZ + maxZ) / 2);
  let radius = 0;
  for (const mesh of group.meshes) {
    const positions = new Float32Array(
      buffers,
      mesh.position_byte_offset,
      mesh.vertex_count * 3
    );
    for (let i = 0; i < positions.length; i += 9) {
      const dx = positions[i] - center.x;
      const dy = positions[i + 1] - center.y;
      const dz = positions[i + 2] - center.z;
      const distance = Math.sqrt(dx * dx + dy * dy + dz * dz);
      if (distance > radius) radius = distance;
    }
  }
  const bounds = { center, radius: Math.max(0.5, radius) };
  plan.bounds.set(group.key, bounds);
  return bounds;
}

interface Pose {
  label: string;
  camera: THREE.PerspectiveCamera;
  fogDensity: number;
}

function poseAerial(
  label: string,
  x: number,
  y: number,
  z: number,
  look: [number, number, number],
  fogDensity: number
): Pose {
  const camera = new THREE.PerspectiveCamera(50, 16 / 9, 1, 16000);
  camera.position.set(x, y, z);
  camera.lookAt(look[0], look[1], look[2]);
  camera.updateMatrixWorld();
  camera.updateProjectionMatrix();
  return { label, camera, fogDensity };
}

function poseStreet(label: string, at: [number, number, number], yaw: number): Pose {
  const camera = new THREE.PerspectiveCamera(72, 16 / 9, 0.2, 900);
  camera.position.set(at[0], at[1] + 1.7, at[2]);
  camera.rotation.set(0, yaw, 0);
  camera.updateMatrixWorld();
  camera.updateProjectionMatrix();
  // A pie de carretera el visor sube la densidad de niebla 5,4 veces.
  return { label, camera, fogDensity: 0.00022 * 5.4 };
}

const first = spline[0]?.pos ?? [0, 0, 0];
const middle = spline[Math.floor(spline.length / 2)]?.pos ?? [0, 0, 0];
const roadY = middle[1];
const poses: Pose[] = [
  poseAerial(
    "aérea a 650 m",
    middle[0],
    roadY + 500,
    middle[2] + 650,
    [middle[0], roadY, middle[2]],
    0.00022
  ),
  poseAerial("aérea a 3,6 km", 0, 3000, 2000, [0, 0, 0], 0.00022 * 0.12),
  poseStreet("a pie, inicio", first, 0),
  poseStreet("a pie, mitad", middle, 1.2),
  poseAerial(
    "aérea en un extremo",
    first[0] + 300,
    first[1] + 400,
    first[2] + 300,
    [middle[0], roadY, middle[2]],
    0.00022
  ),
  poseAerial("aérea a 12 km de alto", 0, 12000, 0, [0, 0, 0], 0.00022 * 0.12),
];

console.log("\n== Lo que se dibuja de verdad: frustum + niebla ==");
for (const pose of poses) {
  pose.camera.updateMatrixWorld();
  const frustum = new THREE.Frustum().setFromProjectionMatrix(
    new THREE.Matrix4().multiplyMatrices(pose.camera.projectionMatrix, pose.camera.matrixWorldInverse)
  );
  const cullDistance = cullDistanceForFog(pose.fogDensity);
  for (const plan of plans) {
    let inFrustum = 0;
    let frustumTriangles = 0;
    let drawn = 0;
    let drawnTriangles = 0;
    for (const group of plan.groups) {
      const bounds = groupBounds(plan, group);
      if (!frustum.intersectsSphere(new THREE.Sphere(bounds.center, bounds.radius))) continue;
      inFrustum += 1;
      frustumTriangles += group.triangles;
      const horizon = group.meshes[0]?.chunk?.startsWith("terrain_far") ?? false;
      const distance = distanceToSphere(
        pose.camera.position.x,
        pose.camera.position.y,
        pose.camera.position.z,
        bounds.center.x,
        bounds.center.y,
        bounds.center.z,
        bounds.radius
      );
      // El anillo del horizonte no se descarta nunca: es el horizonte.
      if (!horizon && distance > cullDistance) continue;
      drawn += 1;
      drawnTriangles += group.triangles;
    }
    console.log(
      `${pose.label.padEnd(22)} · ${plan.policy.label.padEnd(32)} ` +
        `frustum ${fmt(inFrustum).padStart(4)} llamadas / ${fmt(frustumTriangles).padStart(9)} tri` +
        ` · tras la niebla (${fmt(cullDistance)} m) ${fmt(drawn).padStart(4)} / ${fmt(drawnTriangles).padStart(9)}`
    );
  }
}

// --- Lo que cuesta cada muestra de suelo -----------------------------------------------------

function mergedGeometry(group: Planned["groups"][number]): THREE.BufferGeometry {
  let vertexCount = 0;
  let indexCount = 0;
  for (const mesh of group.meshes) {
    vertexCount += mesh.vertex_count;
    indexCount += mesh.index_count;
  }
  const positions = new Float32Array(vertexCount * 3);
  const normals = new Float32Array(vertexCount * 3);
  const uvs = new Float32Array(vertexCount * 2);
  const indices = vertexCount > 65535 ? new Uint32Array(indexCount) : new Uint16Array(indexCount);
  let vertexOffset = 0;
  let indexOffset = 0;
  for (const mesh of group.meshes) {
    positions.set(
      new Float32Array(buffers, mesh.position_byte_offset, mesh.vertex_count * 3),
      vertexOffset * 3
    );
    normals.set(
      new Float32Array(buffers, mesh.normal_byte_offset, mesh.vertex_count * 3),
      vertexOffset * 3
    );
    uvs.set(
      new Float32Array(buffers, mesh.uv_byte_offset, mesh.vertex_count * 2),
      vertexOffset * 2
    );
    const source = new Uint32Array(buffers, mesh.index_byte_offset, mesh.index_count);
    for (let i = 0; i < mesh.index_count; i++) {
      indices[indexOffset + i] = source[i] + vertexOffset;
    }
    vertexOffset += mesh.vertex_count;
    indexOffset += mesh.index_count;
  }
  const geometry = new THREE.BufferGeometry();
  geometry.setAttribute("position", new THREE.BufferAttribute(positions, 3));
  geometry.setAttribute("normal", new THREE.BufferAttribute(normals, 3));
  geometry.setAttribute("uv", new THREE.BufferAttribute(uvs, 2));
  geometry.setIndex(new THREE.BufferAttribute(indices, 1));
  geometry.computeBoundingBox();
  geometry.computeBoundingSphere();
  return geometry;
}

const groundGroups = plans[0].groups.filter((group) => isGroundMaterial(group.material));
const groundGeometries = groundGroups.map(mergedGeometry);
const groundMaterial = new THREE.MeshBasicMaterial({ side: THREE.DoubleSide });
const groundMeshes = groundGeometries.map(
  (geometry) => new THREE.Mesh(geometry, groundMaterial)
);
console.log(
  `\n== Muestra de suelo ==\nMallas de suelo del visor: ${fmt(groundGroups.length)} · ` +
    `${fmt(groundGeometries.reduce((acc, g) => acc + g.getIndex()!.count / 3, 0))} triángulos`
);

const raycaster = new THREE.Raycaster();
const rayOrigin = new THREE.Vector3();
const down = new THREE.Vector3(0, -1, 0);
const candidates: THREE.Mesh[] = [];
function castGroundWithRay(x: number, z: number): number | null {
  candidates.length = 0;
  for (const mesh of groundMeshes) {
    const box = mesh.geometry.boundingBox!;
    if (x >= box.min.x - 2 && x <= box.max.x + 2 && z >= box.min.z - 2 && z <= box.max.z + 2) {
      candidates.push(mesh);
    }
  }
  if (!candidates.length) return null;
  rayOrigin.set(x, 4000, z);
  raycaster.set(rayOrigin, down);
  const hits = raycaster.intersectObjects(candidates, false);
  return hits.length > 0 ? hits[0].point.y : null;
}

const samples: Array<[number, number]> = [];
const stride = Math.max(1, Math.floor(spline.length / 60));
for (let i = 0; i < spline.length; i += stride) {
  samples.push([spline[i].pos[0], spline[i].pos[2]]);
}

let worst = 0;
let hits = 0;
const rayStart = performance.now();
for (const [x, z] of samples) {
  const t = performance.now();
  if (castGroundWithRay(x, z) !== null) hits += 1;
  const cost = performance.now() - t;
  if (cost > worst) worst = cost;
}
const rayTotal = performance.now() - rayStart;
console.log(
  `Rayo contra la malla:     ${fmt(samples.length)} puntos · ${(rayTotal / samples.length).toFixed(
    2
  )} ms de media · peor ${worst.toFixed(1)} ms · ${hits} con suelo debajo · total ${rayTotal.toFixed(0)} ms`
);

const indexStart = performance.now();
const indexes = groundGeometries.map((geometry) =>
  GroundTriangleIndex.build(
    geometry.getAttribute("position").array as Float32Array,
    geometry.getIndex()!.array as Uint16Array | Uint32Array
  )
);
const indexBuildMs = performance.now() - indexStart;
const indexedTriangles = indexes.reduce((acc, index) => acc + index.info.triangles, 0);
const largest = indexes
  .map((index, at) => ({ at, info: index.info }))
  .sort((a, b) => b.info.triangles - a.info.triangles)[0];
console.log(
  `Rejilla de triángulos:    ${fmt(groundGeometries.length)} mallas · ${fmt(
    indexedTriangles
  )} triángulos en ${indexBuildMs.toFixed(0)} ms (la mayor, ${fmt(
    largest?.info.triangles ?? 0
  )} triángulos)`
);

/** La consulta tal como la hace el visor: descarta por caja y pregunta a la rejilla. */
function castGroundWithIndex(x: number, z: number): number | null {
  let best: number | null = null;
  for (let at = 0; at < indexes.length; at++) {
    const box = groundGeometries[at].boundingBox!;
    if (x < box.min.x - 2 || x > box.max.x + 2 || z < box.min.z - 2 || z > box.max.z + 2) continue;
    const height = indexes[at].heightAt(x, z);
    if (height !== null && (best === null || height > best)) best = height;
  }
  return best;
}

let indexHits = 0;
const heightsWithIndex: Array<number | null> = [];
const indexStartQuery = performance.now();
for (const [x, z] of samples) {
  const height = castGroundWithIndex(x, z);
  heightsWithIndex.push(height);
  if (height !== null) indexHits += 1;
}
const indexQueryMs = performance.now() - indexStartQuery;
let differing = 0;
for (let at = 0; at < samples.length; at++) {
  const [x, z] = samples[at];
  const reference = castGroundWithRay(x, z);
  const height = heightsWithIndex[at];
  if ((height === null) !== (reference === null)) {
    differing += 1;
  } else if (height !== null && reference !== null && Math.abs(height - reference) > 0.01) {
    differing += 1;
  }
}
console.log(
  `Rejilla en la consulta:   ${fmt(samples.length)} puntos · ${(
    indexQueryMs / samples.length
  ).toFixed(3)} ms de media · ${indexHits} con suelo debajo · ${differing} respuestas distintas del rayo`
);
console.log(
  `  (un fotograma a 60 fps son 16,7 ms; a pie de carretera la cámara pregunta por el suelo una o dos veces por fotograma)`
);
