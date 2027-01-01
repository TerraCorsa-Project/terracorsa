// SPDX-License-Identifier: AGPL-3.0-or-later

/**
 * Plan de dibujo de la escena de la vista previa: qué mallas del `.kn5` se juntan en un mismo
 * `BufferGeometry` y cuánto cuesta cada grupo.
 *
 * El visor no reconstruye nada: recibe las mismas mallas del exportador y las suma por material
 * para que un pueblo de miles de mallas se dibuje con una llamada por material y no con miles.
 * Aquí vive solo la cuenta —grupos, triángulos y materiales—, sin three ni DOM, para poder
 * comprobarla con pruebas y medir el presupuesto de una escena real sin abrir la ventana.
 */

import type { PreviewMesh } from "./types";

/**
 * Lado del sector con el que se parte un material para poder descartar trozos enteros.
 *
 * Medido con la ruta de prueba (13 004 mallas, 372 materiales, 3,29 M de triángulos): juntar cada
 * material por loseta de 1 100 m en vez de 650 m deja las llamadas de dibujo en un 46 % menos en
 * la vista a pie de carretera y un 40 % menos en la aérea lejana, y los triángulos que se dibujan
 * suben menos de un 3 %. Con 2 000 m las llamadas bajan algo más, pero a pie de carretera los
 * triángulos suben un 33 %: el sector pasa a ser tan grande que el frustum ya no descarta nada.
 */
export const RENDER_SECTOR_M = 1100;
/**
 * Sector de las mallas con LOD (árboles).
 *
 * Las ventanas de LOD se aplican a la caja del grupo, así que un sector mayor mantiene el LOD 0
 * (la copa de verdad) hasta más lejos: cuesta triángulos y se nota poco. Con 500 m las llamadas
 * de árboles bajan a la mitad sin que el detalle se pierda en la vista a pie de carretera.
 */
export const LOD_SECTOR_M = 500;

/** Cómo se reparten las mallas en grupos de dibujo. */
export interface ScenePlanOptions {
  /** Lado del sector de las mallas sin LOD, en metros. */
  sectorM?: number;
  /** Lado del sector de las mallas con LOD, en metros. */
  lodSectorM?: number;
}

/** Un grupo de mallas que comparten material, trozo de `.kn5` y sector. */
export interface PlannedGroup {
  /** Clave del grupo; solo hace falta para agrupar, no se enseña. */
  key: string;
  material: string;
  chunk: string;
  /** Centro del sector en metros, redondeado (`sx,sz`). */
  sector: string;
  lodIn: number;
  lodOut: number;
  meshes: PreviewMesh[];
  triangles: number;
  vertices: number;
  /** Índices del grupo, que es lo que acaba dibujando una llamada. */
  indices: number;
}

/** Lo que cuesta dibujar un plan, sin contar lo que descarte el frustum o la niebla. */
export interface SceneBudget {
  drawCalls: number;
  triangles: number;
  vertices: number;
  /** Materiales distintos que se dibujan, en el orden en que aparecen. */
  materials: string[];
  /** Trozos de `.kn5` de los que sale la escena. */
  chunks: string[];
  /** Mallas del manifiesto que no llegan a dibujarse porque no tienen geometría. */
  skippedMeshes: number;
}

function cellTag(cell: number): string {
  return String(cell);
}

/**
 * Sector de una malla: el centro de su caja XZ, redondeado al sector que le toque.
 *
 * Con un vértice de cada tres basta para situar la caja y el montaje sigue siendo barato; lo que
 * se busca es que dos mallas de la misma manzana caigan en el mismo sector y se junten.
 */
export function meshSectorKey(
  buffers: ArrayBuffer,
  mesh: PreviewMesh,
  sectorSizeM: number
): string {
  const bytes = mesh.vertex_count * 3 * 4;
  if (mesh.vertex_count <= 0 || mesh.position_byte_offset + bytes > buffers.byteLength) {
    return "0,0";
  }
  const positions = new Float32Array(buffers, mesh.position_byte_offset, mesh.vertex_count * 3);
  let minX = Infinity;
  let maxX = -Infinity;
  let minZ = Infinity;
  let maxZ = -Infinity;
  for (let i = 0; i < positions.length; i += 9) {
    const x = positions[i];
    const z = positions[i + 2];
    if (!Number.isFinite(x) || !Number.isFinite(z)) continue;
    minX = Math.min(minX, x);
    maxX = Math.max(maxX, x);
    minZ = Math.min(minZ, z);
    maxZ = Math.max(maxZ, z);
  }
  if (!Number.isFinite(minX)) return "0,0";
  const sx = Math.floor((minX + maxX) * 0.5 / sectorSizeM);
  const sz = Math.floor((minZ + maxZ) * 0.5 / sectorSizeM);
  return `${cellTag(sx)},${cellTag(sz)}`;
}

/**
 * Reparte las mallas del manifiesto en grupos de dibujo, una llamada por grupo.
 *
 * El orden de los grupos y el de las mallas dentro de cada grupo es el del manifiesto, así que
 * juntarlas no cambia ni un triángulo de lo que se ve; solo cambia cuántas llamadas cuesta.
 */
export function planSceneGroups(
  meshes: readonly PreviewMesh[],
  buffers: ArrayBuffer,
  options: ScenePlanOptions = {}
): PlannedGroup[] {
  const sectorM = options.sectorM ?? RENDER_SECTOR_M;
  const lodSectorM = options.lodSectorM ?? LOD_SECTOR_M;
  const byKey = new Map<string, PlannedGroup>();
  for (const mesh of meshes) {
    if (!mesh.index_count || !mesh.vertex_count) continue;
    const lodIn = mesh.lod_in ?? 0;
    const lodOut = mesh.lod_out ?? 0;
    const hasLod = lodIn > 0 || lodOut > 0;
    const sector = meshSectorKey(buffers, mesh, hasLod ? lodSectorM : sectorM);
    const key = `${mesh.material}\u0000${mesh.chunk}\u0000${sector}\u0000${lodIn}\u0000${lodOut}`;
    const group = byKey.get(key);
    if (group) {
      group.meshes.push(mesh);
      group.triangles += Math.floor(mesh.index_count / 3);
      group.vertices += mesh.vertex_count;
      group.indices += mesh.index_count;
    } else {
      byKey.set(key, {
        key,
        material: mesh.material,
        chunk: mesh.chunk,
        sector,
        lodIn,
        lodOut,
        meshes: [mesh],
        triangles: Math.floor(mesh.index_count / 3),
        vertices: mesh.vertex_count,
        indices: mesh.index_count,
      });
    }
  }
  return [...byKey.values()];
}

/** Suma lo que cuesta un plan: llamadas, triángulos, vértices y materiales distintos. */
export function planBudget(
  groups: readonly PlannedGroup[],
  totalMeshes = 0
): SceneBudget {
  const materials: string[] = [];
  const chunks: string[] = [];
  const seenMaterials = new Set<string>();
  const seenChunks = new Set<string>();
  let triangles = 0;
  let vertices = 0;
  let counted = 0;
  for (const group of groups) {
    triangles += group.triangles;
    vertices += group.vertices;
    counted += group.meshes.length;
    if (!seenMaterials.has(group.material)) {
      seenMaterials.add(group.material);
      materials.push(group.material);
    }
    if (!seenChunks.has(group.chunk)) {
      seenChunks.add(group.chunk);
      chunks.push(group.chunk);
    }
  }
  return {
    drawCalls: groups.length,
    triangles,
    vertices,
    materials,
    chunks,
    skippedMeshes: Math.max(0, totalMeshes - counted),
  };
}

/**
 * Distancia a partir de la cual la niebla exponencial de la escena tapa lo que hay detrás.
 *
 * `FogExp2` deja un factor `1 - exp(-(d·k)²)` con la densidad `k`; se despeja la distancia a la
 * que queda el `cutoff` de niebla pedido. Así el recorte por distancia sigue a la niebla que hay
 * de verdad en cada cámara —de día a pie de carretera tapa antes que desde 4 km de altura— y no
 * aparece nunca un borde: lo que se deja de dibujar ya estaba tapado.
 */
export function cullDistanceForFog(
  fogDensity: number,
  cutoff = 0.985,
  maxDistanceM = 20000
): number {
  if (!Number.isFinite(fogDensity) || fogDensity <= 0) return maxDistanceM;
  const clamped = Math.min(0.999999, Math.max(0.001, cutoff));
  const reach = Math.sqrt(-Math.log(1 - clamped)) / fogDensity;
  return Math.min(maxDistanceM, reach);
}

/** Distancia de un punto a una esfera (0 si está dentro), en el plano que sea. */
export function distanceToSphere(
  px: number,
  py: number,
  pz: number,
  cx: number,
  cy: number,
  cz: number,
  radius: number
): number {
  const dx = px - cx;
  const dy = py - cy;
  const dz = pz - cz;
  const distance = Math.sqrt(dx * dx + dy * dy + dz * dz) - radius;
  return distance > 0 ? distance : 0;
}

/** Porción de un plano de cámara que hay que revisar cuando la cámara se ha movido. */
export interface CameraSample {
  x: number;
  y: number;
  z: number;
}

/**
 * True cuando la cámara se ha movido lo suficiente para repetir el reparto por distancia.
 *
 * Quieta —o moviéndose por debajo de `stepM`— el reparto es el mismo y repetirlo cada fotograma
 * solo gasta CPU; el ojo no ve la diferencia.
 */
export function cameraMoved(
  previous: CameraSample | null,
  current: CameraSample,
  stepM = 2.0
): boolean {
  if (!previous) return true;
  const dx = current.x - previous.x;
  const dy = current.y - previous.y;
  const dz = current.z - previous.z;
  return dx * dx + dy * dy + dz * dz >= stepM * stepM;
}
