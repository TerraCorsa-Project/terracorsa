// SPDX-License-Identifier: AGPL-3.0-or-later

/**
 * Altura del suelo bajo un punto, sin lanzar un rayo contra toda la malla.
 *
 * El visor sigue el terreno a pie de carretera: cada fotograma pregunta por la altura del suelo
 * bajo la cámara. Con el `Raycaster` de three eso significa probar **todos** los triángulos de
 * los trozos de calzada y campo que caen en la misma caja, y una loseta de terreno junta cientos
 * de miles: era el gasto más gordo del fotograma a pie de carretera. Aquí los triángulos se
 * reparten una vez en celdas de una rejilla en planta —cada triángulo, en todas las celdas que
 * toca su caja— y la consulta prueba solo los de su celda. Misma respuesta, sin recorrer la malla
 * entera.
 *
 * La rejilla es plana y dispersa en el sentido de que cada celda guarda solo los triángulos que
 * llegan a ella: las celdas de campo vacío no cuestan nada.
 */

/** Resumen de lo que ocupa un índice, para el registro de la vista previa. */
export interface GroundIndexStats {
  /** Celdas de la rejilla en planta. */
  cells: number;
  /** Triángulos indexados. */
  triangles: number;
  /** Lado de la celda, en metros. */
  cellM: number;
  /** Triángulos que cubren más celdas de las que permite el tope y se prueban siempre. */
  largeTriangles: number;
}

/** Celdas como máximo en las que se inscribe un triángulo; más allá, va a la lista de grandes. */
const MAX_CELLS_PER_TRIANGLE = 4096;

/**
 * Rejilla de triángulos en planta de una malla.
 *
 * Se construye una vez por malla (la primera vez que hace falta su altura) y se queda colgada de
 * la geometría: consultar cuesta lo que cuesta una celda, no la malla.
 */
export class GroundTriangleIndex {
  private readonly positions: Float32Array;
  private readonly indices: Uint32Array;
  private readonly minX: number;
  private readonly minZ: number;
  private readonly cellM: number;
  private readonly cols: number;
  private readonly rows: number;
  /** Triángulo `t` de la celda `c` en `triangleIds[cellStart[c] .. cellStart[c + 1])`. */
  private readonly cellStart: Int32Array;
  private readonly triangleIds: Int32Array;
  /** Triángulos enormes, que no caben en una celda y se prueban en todas las consultas. */
  private readonly largeTriangles: Int32Array;
  private readonly stats: GroundIndexStats;

  private constructor(
    positions: Float32Array,
    indices: Uint32Array,
    minX: number,
    minZ: number,
    cellM: number,
    cols: number,
    rows: number,
    cellStart: Int32Array,
    triangleIds: Int32Array,
    largeTriangles: Int32Array
  ) {
    this.positions = positions;
    this.indices = indices;
    this.minX = minX;
    this.minZ = minZ;
    this.cellM = cellM;
    this.cols = cols;
    this.rows = rows;
    this.cellStart = cellStart;
    this.triangleIds = triangleIds;
    this.largeTriangles = largeTriangles;
    this.stats = {
      cells: cols * rows,
      triangles: indices.length / 3,
      cellM,
      largeTriangles: largeTriangles.length,
    };
  }

  get info(): GroundIndexStats {
    return { ...this.stats };
  }

  /**
   * Índice de una malla, a partir de sus posiciones y sus índices como llegan del búfer del `.kn5`.
   *
   * `cellM` se deduce del tamaño de la malla: una loseta de varios kilómetros necesita celdas
   * grandes o la rejilla tendría millones de casillas, y un trozo de calzada de 600 m, pequeñas
   * para que cada consulta mire pocos triángulos.
   */
  static build(
    positions: ArrayLike<number>,
    indices: ArrayLike<number>,
    cellM?: number
  ): GroundTriangleIndex {
    const pos = positions instanceof Float32Array ? positions : Float32Array.from(positions);
    const idx = indices instanceof Uint32Array ? indices : Uint32Array.from(indices);
    let minX = Infinity;
    let minZ = Infinity;
    let maxX = -Infinity;
    let maxZ = -Infinity;
    for (let i = 0; i + 2 < pos.length; i += 3) {
      const x = pos[i];
      const z = pos[i + 2];
      if (!Number.isFinite(x) || !Number.isFinite(z)) continue;
      if (x < minX) minX = x;
      if (x > maxX) maxX = x;
      if (z < minZ) minZ = z;
      if (z > maxZ) maxZ = z;
    }
    if (!Number.isFinite(minX) || !Number.isFinite(minZ)) {
      return new GroundTriangleIndex(
        pos,
        idx,
        0,
        0,
        1,
        1,
        1,
        new Int32Array(2),
        new Int32Array(0),
        new Int32Array(0)
      );
    }
    const span = Math.max(maxX - minX, maxZ - minZ);
    const side = cellM ?? Math.min(64, Math.max(2, span / 256));
    const cols = Math.max(1, Math.min(4096, Math.ceil((maxX - minX) / side) || 1));
    const rows = Math.max(1, Math.min(4096, Math.ceil((maxZ - minZ) / side) || 1));
    const actualCellM = Math.max(side, (maxX - minX) / cols, (maxZ - minZ) / rows);
    const triangleCount = Math.floor(idx.length / 3);

    // La caja en planta de cada triángulo se calcula dos veces (contar y repartir) sin reservar
    // memoria: con mallas de cientos de miles de triángulos una caja por triángulo en el montón
    // costaba más que el reparto entero.
    let cx0 = 0;
    let cx1 = 0;
    let cz0 = 0;
    let cz1 = 0;
    const cellRange = (triangle: number): boolean => {
      let triMinX = Infinity;
      let triMaxX = -Infinity;
      let triMinZ = Infinity;
      let triMaxZ = -Infinity;
      for (let corner = 0; corner < 3; corner++) {
        const vertex = idx[triangle * 3 + corner] * 3;
        const x = pos[vertex];
        const z = pos[vertex + 2];
        if (!Number.isFinite(x) || !Number.isFinite(z)) return false;
        if (x < triMinX) triMinX = x;
        if (x > triMaxX) triMaxX = x;
        if (z < triMinZ) triMinZ = z;
        if (z > triMaxZ) triMaxZ = z;
      }
      cx0 = clampInt(Math.floor((triMinX - minX) / actualCellM), 0, cols - 1);
      cx1 = clampInt(Math.floor((triMaxX - minX) / actualCellM), 0, cols - 1);
      cz0 = clampInt(Math.floor((triMinZ - minZ) / actualCellM), 0, rows - 1);
      cz1 = clampInt(Math.floor((triMaxZ - minZ) / actualCellM), 0, rows - 1);
      return true;
    };

    // Primera pasada: cuántos triángulos caen en cada celda.
    const counts = new Int32Array(cols * rows + 1);
    const large: number[] = [];
    for (let t = 0; t < triangleCount; t++) {
      if (!cellRange(t)) continue;
      if ((cx1 - cx0 + 1) * (cz1 - cz0 + 1) > MAX_CELLS_PER_TRIANGLE) {
        large.push(t);
        continue;
      }
      for (let cz = cz0; cz <= cz1; cz++) {
        for (let cx = cx0; cx <= cx1; cx++) {
          counts[cz * cols + cx] += 1;
        }
      }
    }

    const cellStart = new Int32Array(cols * rows + 1);
    for (let c = 0; c < cols * rows; c++) {
      cellStart[c + 1] = cellStart[c] + counts[c];
    }
    const triangleIds = new Int32Array(cellStart[cols * rows]);
    const cursor = cellStart.slice(0, cols * rows);
    for (let t = 0; t < triangleCount; t++) {
      if (!cellRange(t)) continue;
      if ((cx1 - cx0 + 1) * (cz1 - cz0 + 1) > MAX_CELLS_PER_TRIANGLE) continue;
      for (let cz = cz0; cz <= cz1; cz++) {
        for (let cx = cx0; cx <= cx1; cx++) {
          const cell = cz * cols + cx;
          triangleIds[cursor[cell]] = t;
          cursor[cell] += 1;
        }
      }
    }

    return new GroundTriangleIndex(
      pos,
      idx,
      minX,
      minZ,
      actualCellM,
      cols,
      rows,
      cellStart,
      triangleIds,
      Int32Array.from(large)
    );
  }

  /**
   * Altura de la superficie más alta de la malla sobre `(x, z)`, o `null` si ahí no hay triángulo.
   *
   * Es la misma respuesta que da un rayo hacia abajo: la cara superior, sea cual sea el sentido
   * de sus vértices, como hacía el `Raycaster` con estos materiales de doble cara.
   */
  heightAt(x: number, z: number): number | null {
    let best: number | null = null;
    const cx = Math.floor((x - this.minX) / this.cellM);
    const cz = Math.floor((z - this.minZ) / this.cellM);
    if (cx >= 0 && cx < this.cols && cz >= 0 && cz < this.rows) {
      const cell = cz * this.cols + cx;
      const from = this.cellStart[cell];
      const to = this.cellStart[cell + 1];
      for (let i = from; i < to; i++) {
        const height = this.triangleHeight(this.triangleIds[i], x, z);
        if (height !== null && (best === null || height > best)) best = height;
      }
    }
    for (let i = 0; i < this.largeTriangles.length; i++) {
      const height = this.triangleHeight(this.largeTriangles[i], x, z);
      if (height !== null && (best === null || height > best)) best = height;
    }
    return best;
  }

  /** Altura del triángulo `triangle` en `(x, z)`, o `null` si el punto cae fuera. */
  private triangleHeight(triangle: number, x: number, z: number): number | null {
    const a = this.indices[triangle * 3] * 3;
    const b = this.indices[triangle * 3 + 1] * 3;
    const c = this.indices[triangle * 3 + 2] * 3;
    const ax = this.positions[a];
    const az = this.positions[a + 2];
    const bx = this.positions[b];
    const bz = this.positions[b + 2];
    const cx = this.positions[c];
    const cz = this.positions[c + 2];
    const denominator = (bz - cz) * (ax - cx) + (cx - bx) * (az - cz);
    if (denominator === 0) return null;
    const wa = ((bz - cz) * (x - cx) + (cx - bx) * (z - cz)) / denominator;
    const wb = ((cz - az) * (x - cx) + (ax - cx) * (z - cz)) / denominator;
    const wc = 1 - wa - wb;
    if (wa < -1e-6 || wb < -1e-6 || wc < -1e-6) return null;
    const ay = this.positions[a + 1];
    const by = this.positions[b + 1];
    const cy = this.positions[c + 1];
    const height = wa * ay + wb * by + wc * cy;
    return Number.isFinite(height) ? height : null;
  }
}

function clampInt(value: number, min: number, max: number): number {
  if (!Number.isFinite(value)) return min;
  return Math.min(max, Math.max(min, value));
}
