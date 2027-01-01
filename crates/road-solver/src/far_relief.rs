// SPDX-License-Identifier: AGPL-3.0-or-later

//! Malla del anillo exterior del paisaje: el terreno lejano, hasta donde llega el horizonte.
//!
//! Una rejilla regular de 64 m se comía el presupuesto de triángulos a los 3 km y no llegaba más
//! lejos, así que el horizonte se acababa en una falda de terreno borroso. Aquí la malla es una
//! celda gruesa (unos 200 m) que solo se parte donde el relieve la necesita: por debajo de esa
//! celda la silueta de una cresta se pierde, y por eso las celdas con desnivel se subdividen a la
//! mitad. Todo el anillo comparte una única rejilla, de modo que dos losetas vecinas colocan sus
//! vértices en los mismos puntos y no queda ninguna grieta entre ellas.
//!
//! Tres detalles sostienen lo anterior:
//!
//! * los vértices salen siempre de un índice entero de la rejilla (nunca de promediar posiciones),
//!   así que la misma esquina vale lo mismo en las dos losetas que la tocan, bit a bit;
//! * una celda gruesa que toca a una partida inserta el punto medio de esa arista, que es
//!   exactamente el vértice que la vecina ya tiene: sin T invertidas ni rendijas;
//! * el borde interior del anillo se muestrea al paso del anillo medio, en sus mismas posiciones,
//!   de modo que los dos anillos comparten la línea donde se tocan.

use std::collections::HashMap;

use crate::landscape::{push_oriented, FarTile};
use crate::mesh_gen::{terrain_uv, MeshData, Vertex};
use crate::types::{MeshMaterial, SurfaceKind, TerrainSampler};

/// Celda más gruesa que la malla del anillo puede usar (m). Por encima de esto las crestas se
/// redondean y el terreno lejano deja de leerse como montañas.
pub const FAR_STEP_MAX_M: f64 = 250.0;
/// Celda más fina de la rejilla del anillo (m): solo aparece en escenas de prueba diminutas.
pub const FAR_STEP_MIN_M: f64 = 100.0;
/// Celda a la que apunta el anillo, antes de ajustarla para que divida a la del anillo medio.
pub const FAR_TARGET_STEP_M: f64 = 180.0;
/// Desnivel (m) dentro de una celda que obliga a partirla a la mitad: es lo que conserva la
/// silueta de las crestas a lo lejos.
pub const FAR_REFINE_RELIEF_M: f64 = 55.0;
/// Faldón que cuelga del borde exterior del mundo (m): tapa el canto del anillo.
pub const FAR_EDGE_SKIRT_M: f64 = 300.0;
/// Faldón del borde interior del anillo, bajo el anillo medio (m): tapa la rendija que deja una
/// carretera que llega justo al borde de la caja.
pub const FAR_SEAM_SKIRT_M: f64 = 6.0;

/// El anillo exterior tal como se reparte: la rejilla, el hueco de la caja y las losetas.
///
/// La rejilla se ancla en la esquina de `inner_rect` y su paso divide siempre a la celda del
/// anillo medio, de modo que la caja ocupa un número entero de celdas y su borde cae justo en una
/// línea de la rejilla.
#[derive(Debug, Clone, PartialEq)]
pub struct FarRing {
    /// Esquina de la rejilla, en metros de la proyección (la de `inner_rect`).
    pub origin: [f64; 2],
    /// Paso de la celda gruesa (m).
    pub step_m: f64,
    /// Celdas que cubre el anillo medio, como rango semiabierto `[i0, j0, i1, j1)`.
    pub hole: [i32; 4],
    /// Celdas del anillo, como rango semiabierto que contiene al hueco.
    pub cells: [i32; 4],
    /// Lado de la celda del anillo medio (m): el borde interior se muestrea con su rejilla.
    pub cell_size_m: f64,
    /// Tramos por celda del anillo medio en que se parte el borde interior.
    pub seam_nx: usize,
    /// Desnivel (m) que obliga a partir una celda.
    pub refine_relief_m: f64,
}

impl FarRing {
    /// Reparte el anillo exterior alrededor de `inner_rect`.
    ///
    /// `outer_distance_m` se redondea hacia fuera a un número entero de celdas: el anillo y la
    /// petición de relieve que lo alimenta tienen que cubrir el mismo rectángulo.
    pub fn plan(
        inner_rect: [f64; 4],
        outer_distance_m: f64,
        cell_size_m: f64,
        mid_step_m: f64,
    ) -> Option<Self> {
        let reach_ok = outer_distance_m.is_finite() && outer_distance_m > 0.0;
        if !reach_ok || !inner_rect.iter().all(|v| v.is_finite()) {
            return None;
        }
        let cs = cell_size_m.max(20.0);
        let step = far_step_for_cell(cs);
        let wi = ((inner_rect[2] - inner_rect[0]) / step).round() as i32;
        let hj = ((inner_rect[3] - inner_rect[1]) / step).round() as i32;
        if wi < 1 || hj < 1 {
            return None;
        }
        let rings = (outer_distance_m / step).ceil() as i32;
        if rings < 1 {
            return None;
        }
        let seam_nx = ((cs / mid_step_m.max(2.0)).round() as usize).max(1);
        Some(Self {
            origin: [inner_rect[0], inner_rect[1]],
            step_m: step,
            hole: [0, 0, wi, hj],
            cells: [-rings, -rings, wi + rings, hj + rings],
            cell_size_m: cs,
            seam_nx,
            refine_relief_m: FAR_REFINE_RELIEF_M,
        })
    }

    /// Rectángulo que cubre el anillo entero, `[x_min, z_min, x_max, z_max]`.
    pub fn outer_rect(&self) -> [f64; 4] {
        [
            self.x_at(self.cells[0]),
            self.z_at(self.cells[1]),
            self.x_at(self.cells[2]),
            self.z_at(self.cells[3]),
        ]
    }

    /// Distancia del borde de la caja al del anillo (m).
    pub fn outer_distance_m(&self) -> f64 {
        f64::from(-self.cells[0]) * self.step_m
    }

    /// Celda a la que se puede partir una celda gruesa (m).
    pub fn refine_step_m(&self) -> f64 {
        self.step_m * 0.5
    }

    /// Coordenada `x` de la línea `i` de la rejilla.
    fn x_at(&self, i: i32) -> f64 {
        self.origin[0] + f64::from(i) * self.step_m
    }

    /// Coordenada `z` de la línea `j` de la rejilla.
    fn z_at(&self, j: i32) -> f64 {
        self.origin[1] + f64::from(j) * self.step_m
    }

    /// `true` si la celda la cubre el anillo medio y no hay que dibujarla.
    fn in_hole(&self, i: i32, j: i32) -> bool {
        i >= self.hole[0] && i < self.hole[2] && j >= self.hole[1] && j < self.hole[3]
    }

    /// `true` si la celda cae dentro del anillo.
    fn in_ring(&self, i: i32, j: i32) -> bool {
        i >= self.cells[0] && i < self.cells[2] && j >= self.cells[1] && j < self.cells[3]
    }

    /// Las losetas del anillo: rectángulos de como mucho `max_side_m` metros, alineados a la
    /// rejilla y a los bordes de la caja, de modo que ninguna celda cae entre dos de ellas y
    /// ninguna loseta pisa el anillo medio.
    pub fn tiles(&self, max_side_m: f64) -> Vec<FarTile> {
        let side = (max_side_m.max(self.step_m) / self.step_m).round().max(1.0) as i32;
        let columns = cell_breaks([self.cells[0], self.hole[0], self.hole[2], self.cells[2]], side);
        let rows = cell_breaks([self.cells[1], self.hole[1], self.hole[3], self.cells[3]], side);
        let mut tiles = Vec::new();
        for &(j0, j1) in &rows {
            for &(i0, i1) in &columns {
                // Una loseta que solo cubre celdas de la caja no existe.
                let covered = i0 >= self.hole[0]
                    && i1 <= self.hole[2]
                    && j0 >= self.hole[1]
                    && j1 <= self.hole[3];
                if covered {
                    continue;
                }
                tiles.push(FarTile {
                    index: tiles.len() as u32,
                    rect: [self.x_at(i0), self.z_at(j0), self.x_at(i1), self.z_at(j1)],
                });
            }
        }
        tiles
    }
}

/// Corta el tramo `[0, 1)`, `[1, 2)` y `[2, 3)` del rango de celdas en trozos de como mucho
/// `side` celdas, de modo que los bordes de la caja caigan siempre en una frontera de loseta.
fn cell_breaks(edges: [i32; 4], side: i32) -> Vec<(i32, i32)> {
    let mut breaks = Vec::new();
    for window in edges.windows(2) {
        let (from, to) = (window[0], window[1]);
        if to <= from {
            continue;
        }
        let pieces = ((to - from) as f64 / f64::from(side)).ceil().max(1.0) as i32;
        for piece in 0..pieces {
            let start = from + (to - from) * piece / pieces;
            let end = from + (to - from) * (piece + 1) / pieces;
            if end > start {
                breaks.push((start, end));
            }
        }
    }
    breaks
}

/// Paso de la celda gruesa del anillo para una celda del anillo medio dada (m).
///
/// Tiene que dividir a `cell_size_m`: así la caja ocupa un número entero de celdas, su borde cae
/// en una línea de la rejilla y las cuatro bandas del anillo comparten subdivisiones.
pub fn far_step_for_cell(cell_size_m: f64) -> f64 {
    let cs = cell_size_m.max(1.0);
    let n = (cs / FAR_TARGET_STEP_M).round().max(1.0);
    (cs / n).clamp(FAR_STEP_MIN_M.min(cs), FAR_STEP_MAX_M)
}

/// Qué hay que insertar en un borde de celda para no dejar rendijas.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum EdgeSide {
    /// Borde contra la caja: se muestrea al paso del anillo medio.
    Seam,
    /// Borde contra una celda partida: hay que insertar su punto medio.
    Split,
    /// Borde contra una celda igual: nada que insertar.
    Plain,
}

/// Una celda de la rejilla, entera o partida en cuatro.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
struct Cell {
    i: i32,
    j: i32,
    /// `true` si es un cuarto de la celda `(i, j)`.
    half: bool,
    qx: u8,
    qz: u8,
}

impl Cell {
    fn coarse(i: i32, j: i32) -> Self {
        Self {
            i,
            j,
            half: false,
            qx: 0,
            qz: 0,
        }
    }

    fn child(i: i32, j: i32, qx: u8, qz: u8) -> Self {
        Self {
            i,
            j,
            half: true,
            qx,
            qz,
        }
    }

    /// Esquina `k` en unidades de media celda: `0` suroeste, `1` sureste, `2` noreste, `3`
    /// noroeste (en los ejes de la proyección, `x` hacia el este y `z` hacia el sur).
    fn corner(&self, k: u8) -> (i32, i32) {
        let (i2, j2, span) = if self.half {
            (
                self.i * 2 + i32::from(self.qx),
                self.j * 2 + i32::from(self.qz),
                1,
            )
        } else {
            (self.i * 2, self.j * 2, 2)
        };
        match k {
            0 => (i2, j2),
            1 => (i2 + span, j2),
            2 => (i2 + span, j2 + span),
            _ => (i2, j2 + span),
        }
    }

    /// `true` si el borde `k` está en el contorno de la celda gruesa que lo contiene.
    fn on_parent_edge(&self, k: u8) -> bool {
        if !self.half {
            return true;
        }
        match k {
            0 => self.qz == 0,
            1 => self.qx == 1,
            2 => self.qz == 1,
            _ => self.qx == 0,
        }
    }
}

/// Un punto del contorno de una celda: su posición y, si cae en la rejilla, su índice de vértice.
type RingPoint = (f64, f64, Option<(i32, i32)>);

/// Construye las mallas del anillo, compartiendo vértices y la decisión de qué celdas se parten
/// entre todas las losetas.
pub struct FarMeshBuilder<'a> {
    ring: &'a FarRing,
    terrain: &'a dyn TerrainSampler,
    /// Celdas que se parten, calculadas una sola vez.
    split: HashMap<(i32, i32), bool>,
}

impl<'a> FarMeshBuilder<'a> {
    pub fn new(ring: &'a FarRing, terrain: &'a dyn TerrainSampler) -> Self {
        Self {
            ring,
            terrain,
            split: HashMap::new(),
        }
    }

    /// Malla de una loseta del anillo.
    pub fn tile(&mut self, tile: &FarTile) -> MeshData {
        let [x0, z0, x1, z1] = tile.rect;
        let i0 = ((x0 - self.ring.origin[0]) / self.ring.step_m).round() as i32;
        let i1 = ((x1 - self.ring.origin[0]) / self.ring.step_m).round() as i32;
        let j0 = ((z0 - self.ring.origin[1]) / self.ring.step_m).round() as i32;
        let j1 = ((z1 - self.ring.origin[1]) / self.ring.step_m).round() as i32;
        let mut mesh = MeshData::new(
            tile.mesh_name(),
            "grass",
            SurfaceKind::Grass,
            MeshMaterial::Grass,
            false,
        );
        let mut vertices: HashMap<(i32, i32), u32> = HashMap::new();
        for j in j0..j1 {
            for i in i0..i1 {
                if !self.ring.in_ring(i, j) || self.ring.in_hole(i, j) {
                    continue;
                }
                if self.is_split(i, j) {
                    for qz in 0..2 {
                        for qx in 0..2 {
                            self.emit_cell(
                                &mut mesh,
                                &mut vertices,
                                Cell::child(i, j, qx, qz),
                                tile.rect,
                            );
                        }
                    }
                } else {
                    self.emit_cell(&mut mesh, &mut vertices, Cell::coarse(i, j), tile.rect);
                }
            }
        }
        mesh
    }

    /// `true` si la celda se parte a la mitad para conservar la silueta de una cresta.
    fn is_split(&mut self, i: i32, j: i32) -> bool {
        if let Some(&split) = self.split.get(&(i, j)) {
            return split;
        }
        // Una celda que toca la caja no se parte: su borde con el anillo medio lleva su propia
        // subdivisión y las dos cosas no se pueden mezclar.
        let split = !self.touches_hole(i, j) && self.relief_m(i, j) > self.ring.refine_relief_m;
        self.split.insert((i, j), split);
        split
    }

    /// Desnivel (m) dentro de una celda, en sus esquinas, sus puntos medios y su centro.
    fn relief_m(&self, i: i32, j: i32) -> f64 {
        let (x0, x1) = (self.ring.x_at(i), self.ring.x_at(i + 1));
        let (z0, z1) = (self.ring.z_at(j), self.ring.z_at(j + 1));
        let (xm, zm) = ((x0 + x1) * 0.5, (z0 + z1) * 0.5);
        let mut low = f64::INFINITY;
        let mut high = f64::NEG_INFINITY;
        for (x, z) in [
            (x0, z0),
            (x1, z0),
            (x1, z1),
            (x0, z1),
            (xm, z0),
            (x1, zm),
            (xm, z1),
            (x0, zm),
            (xm, zm),
        ] {
            let height = self.terrain.sample_height(x, z);
            if height.is_finite() {
                low = low.min(height);
                high = high.max(height);
            }
        }
        if low.is_finite() && high.is_finite() {
            (high - low).max(0.0)
        } else {
            0.0
        }
    }

    /// `true` si alguno de los bordes de la celda da a la caja del anillo medio.
    fn touches_hole(&self, i: i32, j: i32) -> bool {
        (0..4).any(|k| self.hole_edge(i, j, k))
    }

    /// `true` si el borde `k` de la celda da a la caja del anillo medio.
    ///
    /// Bordes: `0` en `j` (el de `z` pequeña), `1` en `i + 1`, `2` en `j + 1`, `3` en `i`.
    fn hole_edge(&self, i: i32, j: i32, k: u8) -> bool {
        let hole = self.ring.hole;
        let inside = |v: i32, range: [i32; 2]| v >= range[0] && v < range[1];
        let along_x = inside(i, [hole[0], hole[2]]);
        let along_z = inside(j, [hole[1], hole[3]]);
        match k {
            0 => j == hole[3] && along_x,
            2 => j + 1 == hole[1] && along_x,
            3 => i == hole[2] && along_z,
            1 => i + 1 == hole[0] && along_z,
            _ => false,
        }
    }

    /// `true` si el borde `k` de la celda cae en el borde exterior del mundo.
    fn border_edge(&self, cell: &Cell, k: u8) -> bool {
        if !cell.on_parent_edge(k) {
            return false;
        }
        let ring = self.ring;
        match k {
            0 => cell.j == ring.cells[1],
            2 => cell.j + 1 == ring.cells[3],
            3 => cell.i == ring.cells[0],
            _ => cell.i + 1 == ring.cells[2],
        }
    }

    /// Dibuja una celda: su cara de arriba y los faldones de los bordes que los piden.
    fn emit_cell(
        &mut self,
        mesh: &mut MeshData,
        vertices: &mut HashMap<(i32, i32), u32>,
        cell: Cell,
        tile_rect: [f64; 4],
    ) {
        let mut sides = [EdgeSide::Plain; 4];
        for (k, side) in sides.iter_mut().enumerate() {
            let k = k as u8;
            if cell.on_parent_edge(k) && self.hole_edge(cell.i, cell.j, k) {
                *side = EdgeSide::Seam;
            } else if !cell.half && self.neighbour_split(cell.i, cell.j, k) {
                *side = EdgeSide::Split;
            }
        }

        // El contorno de la celda, borde a borde, con lo que haya que insertar en cada uno. El
        // abanico sale de la primera esquina, que vale para cualquier polígono convexo.
        let mut outline: Vec<RingPoint> = Vec::new();
        let mut starts = [0_usize; 4];
        for k in 0..4u8 {
            starts[k as usize] = outline.len();
            let (from, to) = (cell.corner(k), cell.corner((k + 1) % 4));
            let start = self.lattice_point(from);
            outline.push((start.0, start.1, Some(from)));
            match sides[k as usize] {
                EdgeSide::Plain => {}
                EdgeSide::Split => {
                    let middle = ((from.0 + to.0) / 2, (from.1 + to.1) / 2);
                    let (x, z) = self.lattice_point(middle);
                    outline.push((x, z, Some(middle)));
                }
                EdgeSide::Seam => {
                    let horizontal = from.1 == to.1;
                    let (from_coord, to_coord) = if horizontal {
                        (start.0, self.lattice_point(to).0)
                    } else {
                        (start.1, self.lattice_point(to).1)
                    };
                    for t in self.seam_steps(horizontal, from_coord, to_coord) {
                        let (x, z) = if horizontal {
                            (t, start.1)
                        } else {
                            (start.0, t)
                        };
                        outline.push((x, z, None));
                    }
                }
            }
        }
        let ids: Vec<u32> = outline
            .iter()
            .map(|(x, z, key)| match key {
                Some(key) => self.vertex(mesh, vertices, *key, *x, *z, tile_rect),
                None => self.new_vertex(mesh, *x, *z, tile_rect),
            })
            .collect();
        // El abanico desde la primera esquina cubre el contorno entero.
        let close = ids[0];
        for k in 1..ids.len() - 1 {
            push_oriented(mesh, [close, ids[k], ids[k + 1]], [0.0, 1.0, 0.0]);
        }

        // Faldones: el del borde del mundo tapa el canto del anillo, y el del borde interior tapa
        // la rendija que deja una carretera que llega justo a la caja.
        for k in 0..4u8 {
            let seam = sides[k as usize] == EdgeSide::Seam;
            if !seam && !self.border_edge(&cell, k) {
                continue;
            }
            let drop = if seam {
                FAR_SEAM_SKIRT_M
            } else {
                FAR_EDGE_SKIRT_M
            };
            let first = starts[k as usize];
            let last = if k == 3 { ids.len() - 1 } else { starts[k as usize + 1] };
            let top: Vec<u32> = ids[first..=last].to_vec();
            push_skirt(mesh, &top, drop, edge_outward(k));
        }
    }

    /// `true` si la celda de al lado del borde `k` está partida (y por tanto hay que insertar el
    /// punto medio de esta arista).
    fn neighbour_split(&mut self, i: i32, j: i32, k: u8) -> bool {
        let (ni, nj) = match k {
            0 => (i, j - 1),
            1 => (i + 1, j),
            2 => (i, j + 1),
            _ => (i - 1, j),
        };
        if !self.ring.in_ring(ni, nj) || self.ring.in_hole(ni, nj) {
            return false;
        }
        self.is_split(ni, nj)
    }

    /// Posiciones del borde interior de la celda entre `start` y `end`, a lo largo de `t` (`x` o
    /// `z`), en los mismos puntos que usa el anillo medio y en el orden en que se recorren.
    fn seam_steps(&self, horizontal: bool, start: f64, end: f64) -> Vec<f64> {
        let ring = self.ring;
        let cell_m = ring.cell_size_m;
        let origin = if horizontal {
            ring.origin[0]
        } else {
            ring.origin[1]
        };
        let (low, high) = if start <= end {
            (start, end)
        } else {
            (end, start)
        };
        // Una celda del anillo medio empieza en un múltiplo de `cell_size_m` contado desde el
        // origen de la rejilla, y su malla coloca `seam_nx` tramos iguales desde ahí.
        let dx = cell_m / ring.seam_nx as f64;
        let mut steps = Vec::new();
        let first = ((low - origin) / cell_m).floor() as i64 - 1;
        let last = ((high - origin) / cell_m).ceil() as i64 + 1;
        for cell in first..=last {
            let base = origin + cell as f64 * cell_m;
            for k in 0..=ring.seam_nx {
                let t = base + k as f64 * dx;
                if t > low + 1e-6 && t < high - 1e-6 {
                    steps.push(t);
                }
            }
        }
        steps.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
        steps.dedup_by(|a, b| (*a - *b).abs() < 1e-6);
        if start > end {
            steps.reverse();
        }
        steps
    }

    /// Posición de una línea de la rejilla de media celda.
    fn lattice_point(&self, key: (i32, i32)) -> (f64, f64) {
        (
            self.ring.origin[0] + f64::from(key.0) * self.half_step(),
            self.ring.origin[1] + f64::from(key.1) * self.half_step(),
        )
    }

    /// Media celda: la unidad de la rejilla de vértices.
    fn half_step(&self) -> f64 {
        self.ring.step_m * 0.5
    }

    /// Índice del vértice en una línea de la rejilla, creándolo si es la primera vez que aparece.
    fn vertex(
        &self,
        mesh: &mut MeshData,
        vertices: &mut HashMap<(i32, i32), u32>,
        key: (i32, i32),
        x: f64,
        z: f64,
        tile_rect: [f64; 4],
    ) -> u32 {
        if let Some(&index) = vertices.get(&key) {
            return index;
        }
        let index = self.new_vertex(mesh, x, z, tile_rect);
        vertices.insert(key, index);
        index
    }

    /// Añade un vértice fuera de la rejilla (el borde interior), con su altura de terreno.
    fn new_vertex(&self, mesh: &mut MeshData, x: f64, z: f64, tile_rect: [f64; 4]) -> u32 {
        let height = self.terrain.sample_height(x, z);
        let height = if height.is_finite() { height } else { 0.0 };
        let index = mesh.vertices.len() as u32;
        mesh.vertices.push(Vertex {
            pos: [x as f32, height as f32, z as f32],
            normal: self.normal_at(x, z),
            uv: terrain_uv(tile_rect, x, z),
        });
        index
    }

    /// Normal del terreno en `(x, z)`, por diferencias centrales.
    fn normal_at(&self, x: f64, z: f64) -> [f32; 3] {
        let d = (self.ring.step_m * 0.5).max(1.0);
        let left = self.terrain.sample_height(x - d, z);
        let right = self.terrain.sample_height(x + d, z);
        let down = self.terrain.sample_height(x, z - d);
        let up = self.terrain.sample_height(x, z + d);
        let nx = (left - right) / (2.0 * d);
        let nz = (down - up) / (2.0 * d);
        let length = (nx * nx + 1.0 + nz * nz).sqrt();
        if !length.is_finite() || length <= 0.0 {
            return [0.0, 1.0, 0.0];
        }
        [(nx / length) as f32, (1.0 / length) as f32, (nz / length) as f32]
    }
}

/// Hacia dónde mira el borde `k` de una celda, en horizontal.
fn edge_outward(k: u8) -> [f32; 3] {
    match k {
        0 => [0.0, 0.0, -1.0],
        1 => [1.0, 0.0, 0.0],
        2 => [0.0, 0.0, 1.0],
        _ => [-1.0, 0.0, 0.0],
    }
}

/// Cuelga una tira vertical de los vértices `top` hacia abajo, mirando hacia `outward`.
fn push_skirt(mesh: &mut MeshData, top: &[u32], drop_m: f64, outward: [f32; 3]) {
    if top.len() < 2 {
        return;
    }
    let first = mesh.vertices.len() as u32;
    for &index in top {
        let vertex = mesh.vertices[index as usize];
        mesh.vertices.push(Vertex {
            pos: [vertex.pos[0], vertex.pos[1] - drop_m as f32, vertex.pos[2]],
            normal: outward,
            uv: vertex.uv,
        });
    }
    for k in 0..top.len() - 1 {
        let a = top[k];
        let b = top[k + 1];
        let a_low = first + k as u32;
        let b_low = first + k as u32 + 1;
        push_oriented(mesh, [a, a_low, b], outward);
        push_oriented(mesh, [b, a_low, b_low], outward);
    }
}

/// Mallas de todas las losetas del anillo, compartiendo vértices y decisiones entre ellas.
pub fn emit_far_tiles(
    ring: &FarRing,
    tiles: &[FarTile],
    terrain: &dyn TerrainSampler,
) -> Vec<MeshData> {
    let mut builder = FarMeshBuilder::new(ring, terrain);
    tiles.iter().map(|tile| builder.tile(tile)).collect()
}

/// Malla de una loseta suelta, sin compartir nada con las demás (para pruebas y usos sueltos).
pub fn emit_far_tile(tile: &FarTile, ring: &FarRing, terrain: &dyn TerrainSampler) -> MeshData {
    FarMeshBuilder::new(ring, terrain).tile(tile)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::square::Squared;
    use crate::landscape::{emit_mid_tile, RingSettings, plan_rings};
    use std::collections::BTreeMap;

    /// Relief with one sharp crest running north-south, plus a gentle swell, so a mesh that
    /// samples the ground too rarely shows it.
    struct Crest {
        height_m: f64,
        width_m: f64,
    }

    impl TerrainSampler for Crest {
        fn sample_height(&self, x: f64, z: f64) -> f64 {
            let crest = self.height_m * (-(x / self.width_m).squared()).exp();
            let swell = 20.0 * (z / 900.0).sin();
            crest + swell
        }
    }

    fn flat() -> impl TerrainSampler {
        struct Flat;
        impl TerrainSampler for Flat {
            fn sample_height(&self, _x: f64, _z: f64) -> f64 {
                100.0
            }
        }
        Flat
    }

    /// Height of a mesh's surface at `(x, z)`, interpolating the triangle that covers it.
    fn surface_height(mesh: &MeshData, x: f64, z: f64) -> Option<f64> {
        let (xf, zf) = (x as f32, z as f32);
        for tri in mesh.indices.as_chunks::<3>().0 {
            let p: [ [f32; 3]; 3] = [
                mesh.vertices[tri[0] as usize].pos,
                mesh.vertices[tri[1] as usize].pos,
                mesh.vertices[tri[2] as usize].pos,
            ];
            let den = (p[1][2] - p[2][2]) * (p[0][0] - p[2][0])
                + (p[2][0] - p[1][0]) * (p[0][2] - p[2][2]);
            if den.abs() < 1e-9 {
                continue;
            }
            let w0 = ((p[1][2] - p[2][2]) * (xf - p[2][0]) + (p[2][0] - p[1][0]) * (zf - p[2][2]))
                / den;
            let w1 = ((p[2][2] - p[0][2]) * (xf - p[2][0]) + (p[0][0] - p[2][0]) * (zf - p[2][2]))
                / den;
            let w2 = 1.0 - w0 - w1;
            if w0 >= -1e-4 && w1 >= -1e-4 && w2 >= -1e-4 {
                let y = w0 * p[0][1] + w1 * p[1][1] + w2 * p[2][1];
                return Some(f64::from(y));
            }
        }
        None
    }

    /// Every edge of the ring, keyed by the exact bits of its two ends.
    fn edges(meshes: &[MeshData]) -> BTreeMap<[[u32; 3]; 2], usize> {
        let mut count = BTreeMap::new();
        for mesh in meshes {
            for tri in mesh.indices.as_chunks::<3>().0 {
                for k in 0..3 {
                    let a = mesh.vertices[tri[k] as usize].pos;
                    let b = mesh.vertices[tri[(k + 1) % 3] as usize].pos;
                    let key = |p: [f32; 3]| [p[0].to_bits(), p[1].to_bits(), p[2].to_bits()];
                    let (low, high) = (key(a), key(b));
                    let pair = if low <= high { [low, high] } else { [high, low] };
                    *count.entry(pair).or_insert(0) += 1;
                }
            }
        }
        count
    }

    fn box_plan(horizon_m: f64, cell_m: f64) -> (FarRing, Vec<FarTile>) {
        let ring = FarRing::plan([0.0, 0.0, 1_600.0, 1_600.0], horizon_m, cell_m, 12.0)
            .expect("anillo");
        let tiles = ring.tiles(4_000.0);
        (ring, tiles)
    }

    #[test]
    fn the_ring_reaches_the_distance_it_was_asked_for() {
        let (ring, tiles) = box_plan(12_000.0, 400.0);
        let outer = ring.outer_rect();
        assert!(outer[0] <= -12_000.0 && outer[1] <= -12_000.0);
        assert!(outer[2] >= 1_600.0 + 12_000.0 && outer[3] >= 1_600.0 + 12_000.0);
        // El paso es divisor de la celda del anillo medio, para que la caja caiga en la rejilla.
        let ratio = 400.0 / ring.step_m;
        assert!((ratio - ratio.round()).abs() < 1e-9, "paso {} no divide 400", ring.step_m);
        assert!(
            (FAR_STEP_MIN_M..=FAR_STEP_MAX_M).contains(&ring.step_m),
            "celda de {} m fuera del presupuesto",
            ring.step_m
        );

        // Cada celda del anillo cae en una loseta y solo en una.
        let mut seen: BTreeMap<(i32, i32), u32> = BTreeMap::new();
        for tile in &tiles {
            let i0 = ((tile.rect[0] - ring.origin[0]) / ring.step_m).round() as i32;
            let i1 = ((tile.rect[2] - ring.origin[0]) / ring.step_m).round() as i32;
            let j0 = ((tile.rect[1] - ring.origin[1]) / ring.step_m).round() as i32;
            let j1 = ((tile.rect[3] - ring.origin[1]) / ring.step_m).round() as i32;
            for j in j0..j1 {
                for i in i0..i1 {
                    if ring.in_hole(i, j) {
                        continue;
                    }
                    assert!(ring.in_ring(i, j), "la loseta se sale del anillo en ({i}, {j})");
                    *seen.entry((i, j)).or_insert(0) += 1;
                }
            }
        }
        let cells = (ring.cells[2] - ring.cells[0]) * (ring.cells[3] - ring.cells[1]);
        let hole = (ring.hole[2] - ring.hole[0]) * (ring.hole[3] - ring.hole[1]);
        assert_eq!(seen.len(), (cells - hole) as usize, "faltan celdas del anillo");
        assert!(seen.values().all(|&times| times == 1), "una celda está en dos losetas");
    }

    #[test]
    fn the_ring_is_watertight_between_tiles_and_where_the_ground_breaks() {
        let (ring, tiles) = box_plan(6_000.0, 400.0);
        let terrain = Crest {
            height_m: 700.0,
            width_m: 500.0,
        };
        let meshes = emit_far_tiles(&ring, &tiles, &terrain);
        assert_eq!(meshes.len(), tiles.len());
        // Sin grietas: toda arista que no está en el borde del mundo ni en el de la caja la
        // comparten dos triángulos.
        let outer = ring.outer_rect();
        let hole = [
            ring.origin[0],
            ring.origin[1],
            ring.origin[0] + f64::from(ring.hole[2]) * ring.step_m,
            ring.origin[1] + f64::from(ring.hole[3]) * ring.step_m,
        ];
        let on_line = |value: f32, line: f64| (f64::from(value) - line).abs() < 1e-3;
        let on_border = |p: [f32; 3]| {
            on_line(p[0], outer[0])
                || on_line(p[0], outer[2])
                || on_line(p[2], outer[1])
                || on_line(p[2], outer[3])
                || on_line(p[0], hole[0])
                || on_line(p[0], hole[2])
                || on_line(p[2], hole[1])
                || on_line(p[2], hole[3])
        };
        let mut open = Vec::new();
        for (edge, times) in edges(&meshes) {
            if times != 1 {
                continue;
            }
            let a = [
                f32::from_bits(edge[0][0]),
                f32::from_bits(edge[0][1]),
                f32::from_bits(edge[0][2]),
            ];
            let b = [
                f32::from_bits(edge[1][0]),
                f32::from_bits(edge[1][1]),
                f32::from_bits(edge[1][2]),
            ];
            if on_border(a) && on_border(b) {
                continue;
            }
            open.push((a, b));
        }
        assert!(
            open.is_empty(),
            "{} aristas abiertas dentro del anillo, la primera {:?}",
            open.len(),
            open.first()
        );
    }

    #[test]
    fn a_crest_keeps_its_height_and_the_cells_stay_coarse_where_the_ground_is_smooth() {
        let (ring, tiles) = box_plan(8_000.0, 400.0);
        let terrain = Crest {
            height_m: 500.0,
            width_m: 400.0,
        };
        let meshes = emit_far_tiles(&ring, &tiles, &terrain);
        let triangles: usize = meshes.iter().map(|mesh| mesh.indices.len() / 3).sum();
        // La cresta está en `x = 0`, así que la silueta se mide cruzando la línea con una recta.
        for z in [-4_000.0, -1_500.0, 2_500.0] {
            let truth = terrain.sample_height(0.0, z);
            let mut best: f64 = f64::NEG_INFINITY;
            for step in 0..400 {
                let x = -800.0 + f64::from(step) * 4.0;
                for mesh in &meshes {
                    if let Some(height) = surface_height(mesh, x, z) {
                        best = best.max(height);
                    }
                }
            }
            assert!(
                best.is_finite(),
                "la malla no cubre la línea z = {z} del anillo"
            );
            assert!(
                (truth - best).abs() <= 20.0,
                "la cresta se queda en {best:.1} m y el terreno está a {truth:.1} m (z = {z})"
            );
        }
        // Con celdas de 200 m, partir solo donde el relieve lo pide tiene que salir mucho más
        // barato que una rejilla fina que cubra el anillo entero.
        let uniform_fine = {
            let mut total = 0;
            for tile in &tiles {
                let nx = ((tile.rect[2] - tile.rect[0]) / 100.0).round() as usize;
                let nz = ((tile.rect[3] - tile.rect[1]) / 100.0).round() as usize;
                total += nx * nz * 2;
            }
            total
        };
        assert!(
            triangles * 2 < uniform_fine,
            "{triangles} triángulos frente a {uniform_fine} de una rejilla de 100 m"
        );
    }

    #[test]
    fn the_ring_meets_the_middle_ring_at_the_same_heights() {
        // Una caja de dos por dos celdas, sin pasillo, con el anillo 1 completo: el borde de la
        // caja es la línea que comparten los dos anillos.
        let cell_m = 400.0;
        let mut settings = RingSettings::new(cell_m);
        settings.outer_distance_m = 3_000.0;
        let plan = plan_rings([0.0, 0.0, 800.0, 800.0], &Default::default(), &settings);
        let ring = plan.far_ring.clone().expect("anillo");
        let terrain = Crest {
            height_m: 400.0,
            width_m: 260.0,
        };
        let mids: Vec<MeshData> = plan
            .mid_cells
            .iter()
            .map(|&cell| emit_mid_tile(cell, cell_m, plan.mid_step_m, &terrain))
            .collect();
        let fars = emit_far_tiles(&ring, &plan.far_tiles, &terrain);
        // A lo largo de la línea donde se tocan, los dos anillos tienen la misma altura.
        let mut worst = 0.0_f64;
        let mut checked = 0;
        type Spot = fn(f64) -> (f64, f64);
        let lines: [(f64, f64, Spot); 4] = [
            (0.0, 1_600.0, |t: f64| (t, 0.0)),
            (0.0, 1_600.0, |t: f64| (t, 800.0)),
            (0.0, 1_600.0, |t: f64| (0.0, t * 0.5)),
            (0.0, 1_600.0, |t: f64| (800.0, t * 0.5)),
        ];
        for (from, to, spot) in lines {
            let mut t = from + 3.7;
            while t < to {
                let (x, z) = spot(t);
                let mid = mids
                    .iter()
                    .filter_map(|mesh| surface_height(mesh, x, z))
                    .fold(f64::NEG_INFINITY, f64::max);
                let far = fars
                    .iter()
                    .filter_map(|mesh| surface_height(mesh, x, z))
                    .fold(f64::NEG_INFINITY, f64::max);
                if mid.is_finite() && far.is_finite() {
                    worst = worst.max((mid - far).abs());
                    checked += 1;
                }
                t += 7.3;
            }
        }
        assert!(checked > 100, "solo {checked} puntos en la línea de unión");
        assert!(
            worst <= 0.05,
            "los dos anillos se separan {worst:.3} m en la línea donde se tocan"
        );
    }

    #[test]
    fn the_ring_is_only_for_looking_and_never_names_a_collision_surface() {
        let (ring, tiles) = box_plan(4_000.0, 400.0);
        let meshes = emit_far_tiles(&ring, &tiles, &flat());
        for mesh in &meshes {
            assert!(!mesh.is_physics, "{} tiene física", mesh.name);
            assert!(
                !mesh.name.starts_with(|c: char| c.is_ascii_digit()),
                "{} lleva prefijo de superficie de colisión",
                mesh.name
            );
            assert!(mesh.vertices.iter().all(|v| v.pos[1].is_finite()));
        }
    }

    #[test]
    fn a_flat_ground_costs_two_triangles_per_cell() {
        let (ring, tiles) = box_plan(4_000.0, 400.0);
        let meshes = emit_far_tiles(&ring, &tiles, &flat());
        let triangles: usize = meshes.iter().map(|mesh| mesh.indices.len() / 3).sum();
        let cells = (ring.cells[2] - ring.cells[0]) * (ring.cells[3] - ring.cells[1]);
        let hole = (ring.hole[2] - ring.hole[0]) * (ring.hole[3] - ring.hole[1]);
        let ring_cells = (cells - hole) as usize;
        // Dos triángulos por celda, más los faldones del borde del mundo.
        assert!(
            triangles >= ring_cells * 2,
            "{triangles} triángulos para {ring_cells} celdas"
        );
        assert!(
            triangles < ring_cells * 2 + 8_000,
            "{triangles} triángulos para {ring_cells} celdas en llano"
        );
    }
}
  
