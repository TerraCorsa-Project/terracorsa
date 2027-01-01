// SPDX-License-Identifier: AGPL-3.0-or-later

//! Dónde enseña bosque la foto aérea, y a qué distancia de la ruta está cada cosa.
//!
//! OSM marca pocos bosques, y los árboles que de ahí salen no bastan para que se vea monte donde
//! la foto lo enseña. La foto de cada loseta ya está en memoria: se parte en bloques de unos 8 m
//! y un bloque oscuro y verdoso cuenta como bosque. Los pinares del PNOA son casi negros
//! (luminancia por debajo de 66 sobre 255), el matorral y la roca son más claros, y la sombra
//! de una peña es gris, no verde.

use std::collections::BTreeMap;

use terracorsa_road_solver::square::Squared;

use terracorsa_ac_formats::decode_image_rgba8;
use terracorsa_road_solver::surface::mesh_guard::guarded;

use super::*;

/// Lado de un bloque de la máscara (m).
const BLOCK_M: f64 = 8.0;
/// Luminancia media por debajo de la cual un bloque puede ser bosque.
const FOREST_MAX_LUMINANCE: f32 = 66.0;

/// ¿Es bosque un bloque de color medio `(r, g, b)` (0-255)? Oscuro y más verde que rojo o azul.
pub(super) fn is_forest_colour(r: f32, g: f32, b: f32) -> bool {
    let luminance = 0.2126 * r + 0.7152 * g + 0.0722 * b;
    luminance < FOREST_MAX_LUMINANCE && g >= 0.97 * r && g >= 1.05 * b
}

/// Información de especie/tamaño que un bloque de 8 m aporta a `build_trees` sin alterar la
/// máscara de bosque.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(super) struct ForestBlockInfo {
    pub is_forest: bool,
    pub luminance: u8,
    /// Cuántos de los 8 bloques vecinos dentro de la loseta son bosque (`0..=8`).
    pub forest_neighbors: u8,
}

/// What the aerial photo shows on one block of ground, as far as the verges are concerned.
///
/// The four classes are the ones that decide what grows next to the road: dry grass of the open
/// hillside, greener grass of the shaded or watered stretches, the dark scrub of the photo, bare
/// earth of ploughed or trodden ground and stone of gravel, rock and grey roofs.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(super) enum GroundClass {
    DryGrass,
    Grass,
    Scrub,
    BareEarth,
    Stone,
}

/// Class of a block of mean colour `(r, g, b)` in `0-255`.
///
/// `forest` is the verdict of [`is_forest_colour`], so a block the tree pass calls wood is scrub
/// here too and the two passes never disagree about the same texels.
pub(super) fn classify_ground(r: f32, g: f32, b: f32, forest: bool) -> GroundClass {
    if forest || is_forest_colour(r, g, b) {
        return GroundClass::Scrub;
    }
    let max = r.max(g).max(b);
    let min = r.min(g).min(b);
    let saturation = if max > 1.0 { (max - min) / max } else { 0.0 };
    // Only a truly colourless block is stone: the dry pasture of the photo is a pale beige and
    // still has some colour in it, and calling that stone fills the verge with pebbles.
    if saturation < 0.09 {
        return GroundClass::Stone;
    }
    if g >= 1.02 * r && g >= 1.02 * b {
        // A yellow-green pasture and a fresh green one are both grass, the first drier.
        if g >= 1.14 * r {
            GroundClass::Grass
        } else {
            GroundClass::DryGrass
        }
    // Bare earth is red-dominant; a dry pasture is nearly as green as it is red and stays grass.
    } else if r > 1.06 * g && b < 0.90 * r {
        GroundClass::BareEarth
    } else {
        GroundClass::DryGrass
    }
}

/// Máscara de bosque de una loseta, en bloques de [`BLOCK_M`].
struct ForestTile {
    rect: [f64; 4],
    cols: usize,
    rows: usize,
    forest: Vec<bool>,
    luminance: Vec<u8>,
    /// Clase de suelo de cada bloque, leída del mismo píxel medio que la máscara.
    ground: Vec<GroundClass>,
}

impl ForestTile {
    fn from_image(rect: [f64; 4], bytes: &[u8]) -> Option<Self> {
        let (width, height, rgba) = decode_image_rgba8(bytes).ok()?;
        if width == 0 || height == 0 {
            return None;
        }
        let tile_m = (rect[2] - rect[0]).max(1.0);
        let metres_per_pixel = tile_m / f64::from(width);
        let block_px = ((BLOCK_M / metres_per_pixel).round() as u32).max(1);
        let cols = (width / block_px).max(1) as usize;
        let rows = (height / block_px).max(1) as usize;
        let mut forest = vec![false; cols * rows];
        let mut luminance = vec![128_u8; cols * rows];
        let mut ground = vec![GroundClass::DryGrass; cols * rows];
        for row in 0..rows {
            for col in 0..cols {
                let (mut r, mut g, mut b) = (0.0_f32, 0.0_f32, 0.0_f32);
                let mut count = 0.0_f32;
                let y_end = (((row + 1) as u32) * block_px).min(height);
                let x_end = (((col + 1) as u32) * block_px).min(width);
                for y in (row as u32 * block_px)..y_end {
                    for x in (col as u32 * block_px)..x_end {
                        let at = ((y * width + x) * 4) as usize;
                        r += f32::from(rgba[at]);
                        g += f32::from(rgba[at + 1]);
                        b += f32::from(rgba[at + 2]);
                        count += 1.0;
                    }
                }
                if count > 0.0 {
                    let (mr, mg, mb) = (r / count, g / count, b / count);
                    let idx = row * cols + col;
                    forest[idx] = is_forest_colour(mr, mg, mb);
                    let lum = 0.2126 * mr + 0.7152 * mg + 0.0722 * mb;
                    luminance[idx] = lum.round().clamp(0.0, 255.0) as u8;
                    ground[idx] = classify_ground(mr, mg, mb, forest[idx]);
                }
            }
        }
        Some(Self {
            rect,
            cols,
            rows,
            forest,
            luminance,
            ground,
        })
    }

    /// `true` when `(x, z)` falls inside the ground this photo covers.
    fn contains(&self, x: f64, z: f64) -> bool {
        let [x0, z0, x1, z1] = self.rect;
        x >= x0 && x < x1 && z >= z0 && z < z1
    }

    fn block_coords_at(&self, x: f64, z: f64) -> Option<(usize, usize)> {
        let [x0, z0, x1, z1] = self.rect;
        if x < x0 || x >= x1 || z < z0 || z >= z1 {
            return None;
        }
        let col = ((((x - x0) / (x1 - x0)) * self.cols as f64) as usize).min(self.cols - 1);
        let row = ((((z - z0) / (z1 - z0)) * self.rows as f64) as usize).min(self.rows - 1);
        Some((col, row))
    }

    fn block_at(&self, x: f64, z: f64) -> Option<usize> {
        self.block_coords_at(x, z)
            .map(|(col, row)| row * self.cols + col)
    }

    fn info_at(&self, x: f64, z: f64) -> Option<ForestBlockInfo> {
        let (col, row) = self.block_coords_at(x, z)?;
        let idx = row * self.cols + col;
        let mut neighbors = 0_u8;
        for dr in -1_isize..=1 {
            for dc in -1_isize..=1 {
                if dr == 0 && dc == 0 {
                    continue;
                }
                let nr = row as isize + dr;
                let nc = col as isize + dc;
                if nr >= 0
                    && nr < self.rows as isize
                    && nc >= 0
                    && nc < self.cols as isize
                    && self.forest[nr as usize * self.cols + nc as usize]
                {
                    neighbors += 1;
                }
            }
        }
        Some(ForestBlockInfo {
            is_forest: self.forest[idx],
            luminance: self.luminance[idx],
            forest_neighbors: neighbors,
        })
    }
}

/// Dónde hay bosque en la foto de las losetas con foto.
#[derive(Default)]
pub(super) struct ForestMask {
    cell_m: f64,
    tiles: BTreeMap<(i32, i32), Vec<ForestTile>>,
}

impl ForestMask {
    /// Lee la foto de cada loseta de la rejilla de `cell_m` metros, de una en una por hilo.
    ///
    /// Una loseta de la rejilla puede traer la foto de la celda entera o la de uno de sus cuartos
    /// (las celdas junto a la carretera se parten para pedir la foto más nítida), así que cada
    /// celda guarda todas las fotos que la cubren y la consulta elige por coordenada.
    pub(super) fn from_tiles(
        tiles: &[TerrainTileTexture],
        cell_m: f64,
        pool: &rayon::ThreadPool,
    ) -> Self {
        use rayon::prelude::*;
        let cell_m = cell_m.max(20.0);
        let decoded: Vec<((i32, i32), Option<ForestTile>)> = pool.install(|| {
            tiles
                .par_iter()
                // Las losetas del horizonte no tienen árboles encima: no se leen. Tampoco el
                // suelo pintado sin foto, que no es una foto de ningún bosque.
                .filter(|tile| {
                    tile.cell_x < terracorsa_road_solver::FAR_TILE_KEY_BASE && !tile.synthetic
                })
                .map(|tile| {
                    let [x0, z0, x1, z1] =
                        tile.slot.local_rect(tile.cell_x, tile.cell_z, cell_m);
                    // A photo that the decoder chokes on costs this tile's mask, not the build.
                    let forest = guarded(|| ForestTile::from_image([x0, z0, x1, z1], &tile.bytes))
                        .ok()
                        .flatten();
                    ((tile.cell_x, tile.cell_z), forest)
                })
                .collect()
        });
        let mut mask = Self {
            cell_m,
            tiles: BTreeMap::new(),
        };
        for (cell, tile) in decoded {
            if let Some(tile) = tile {
                mask.tiles.entry(cell).or_default().push(tile);
            }
        }
        mask
    }

    fn tiles_of(&self, x: f64, z: f64) -> Option<&Vec<ForestTile>> {
        let cell = (
            (x / self.cell_m).floor() as i32,
            (z / self.cell_m).floor() as i32,
        );
        self.tiles
            .get(&cell)
            .filter(|tiles| tiles.iter().any(|tile| tile.contains(x, z)))
    }

    pub(super) fn is_empty(&self) -> bool {
        self.tiles.is_empty()
    }

    /// ¿Enseña bosque la foto en `(x, z)`? `false` donde no hay foto.
    pub(super) fn is_forest(&self, x: f64, z: f64) -> bool {
        self.tiles_of(x, z)
            .and_then(|tiles| {
                tiles
                    .iter()
                    .find_map(|tile| tile.block_at(x, z).map(|block| tile.forest[block]))
            })
            .unwrap_or(false)
    }

    /// What the photo shows on the ground at `(x, z)`, `None` where there is no photo.
    pub(super) fn ground_class(&self, x: f64, z: f64) -> Option<GroundClass> {
        self.tiles_of(x, z).and_then(|tiles| {
            tiles
                .iter()
                .find_map(|tile| tile.block_at(x, z).map(|block| tile.ground[block]))
        })
    }

    /// Contexto del bloque de la foto en `(x, z)` para deducir especie y tamaño.
    pub(super) fn block_info(&self, x: f64, z: f64) -> Option<ForestBlockInfo> {
        self.tiles_of(x, z).and_then(|tiles| {
            tiles.iter().find_map(|tile| tile.info_at(x, z))
        })
    }

    /// Centro de cada bloque de bosque, en el orden estable de las losetas.
    pub(super) fn forest_blocks(&self) -> Vec<[f64; 2]> {
        let mut out = Vec::new();
        for tiles in self.tiles.values() {
            for tile in tiles {
                let [x0, z0, x1, z1] = tile.rect;
                let dx = (x1 - x0) / tile.cols as f64;
                let dz = (z1 - z0) / tile.rows as f64;
                for row in 0..tile.rows {
                    for col in 0..tile.cols {
                        if tile.forest[row * tile.cols + col] {
                            out.push([
                                x0 + (col as f64 + 0.5) * dx,
                                z0 + (row as f64 + 0.5) * dz,
                            ]);
                        }
                    }
                }
            }
        }
        out
    }

    /// Fracción de bloques que son bosque, para el registro.
    pub(super) fn forest_fraction(&self) -> f64 {
        let (mut forest, mut total) = (0_usize, 0_usize);
        for tiles in self.tiles.values() {
            for tile in tiles {
                forest += tile.forest.iter().filter(|&&f| f).count();
                total += tile.forest.len();
            }
        }
        if total == 0 {
            0.0
        } else {
            forest as f64 / total as f64
        }
    }
}

/// Distancia a la ruta en una rejilla gruesa, para repartir los árboles de más cerca a más
/// lejos sin medir contra cada muestra de la calzada.
pub(super) struct DistanceField {
    x0: f64,
    z0: f64,
    cell_m: f64,
    cols: usize,
    rows: usize,
    dist_m: Vec<f32>,
}

impl DistanceField {
    #[cfg(test)]
    /// Campo de distancias a `points` (la ruta), con un margen de `pad_m` alrededor.
    pub(super) fn from_points(points: &[[f64; 2]], pad_m: f64, cell_m: f64) -> Option<Self> {
        Self::from_streets(points, f64::INFINITY, pad_m, cell_m)
    }

    /// The same for several streets one after another: two points further apart than `break_m`
    /// are the end of one and the start of the next, with no road between them.
    pub(super) fn from_streets(
        points: &[[f64; 2]],
        break_m: f64,
        pad_m: f64,
        cell_m: f64,
    ) -> Option<Self> {
        let first = points.first()?;
        let (mut min_x, mut max_x, mut min_z, mut max_z) = (first[0], first[0], first[1], first[1]);
        for p in points {
            min_x = min_x.min(p[0]);
            max_x = max_x.max(p[0]);
            min_z = min_z.min(p[1]);
            max_z = max_z.max(p[1]);
        }
        let x0 = min_x - pad_m;
        let z0 = min_z - pad_m;
        let cols = (((max_x + pad_m - x0) / cell_m).ceil() as usize + 1).clamp(2, 4096);
        let rows = (((max_z + pad_m - z0) / cell_m).ceil() as usize + 1).clamp(2, 4096);
        let far = f32::MAX / 4.0;
        let mut dist_m = vec![far; cols * rows];
        let mut mark = |x: f64, z: f64| {
            let col = (((x - x0) / cell_m).round() as isize).clamp(0, cols as isize - 1) as usize;
            let row = (((z - z0) / cell_m).round() as isize).clamp(0, rows as isize - 1) as usize;
            dist_m[row * cols + col] = 0.0;
        };
        for pair in points.windows(2) {
            let len = ((pair[1][0] - pair[0][0]).squared() + (pair[1][1] - pair[0][1]).squared()).sqrt();
            if len > break_m {
                mark(pair[0][0], pair[0][1]);
                mark(pair[1][0], pair[1][1]);
                continue;
            }
            let pieces = (len / (cell_m * 0.5)).ceil().max(1.0) as usize;
            for k in 0..=pieces {
                let t = k as f64 / pieces as f64;
                mark(
                    pair[0][0] + (pair[1][0] - pair[0][0]) * t,
                    pair[0][1] + (pair[1][1] - pair[0][1]) * t,
                );
            }
        }
        if points.len() == 1 {
            mark(points[0][0], points[0][1]);
        }
        // Transformada de distancia 3-4 en dos pasadas (ortogonal 1, diagonal 1,414 celdas).
        let step = cell_m as f32;
        let diag = step * std::f32::consts::SQRT_2;
        for row in 0..rows {
            for col in 0..cols {
                let here = row * cols + col;
                let mut best = dist_m[here];
                if col > 0 {
                    best = best.min(dist_m[here - 1] + step);
                }
                if row > 0 {
                    best = best.min(dist_m[here - cols] + step);
                    if col > 0 {
                        best = best.min(dist_m[here - cols - 1] + diag);
                    }
                    if col + 1 < cols {
                        best = best.min(dist_m[here - cols + 1] + diag);
                    }
                }
                dist_m[here] = best;
            }
        }
        for row in (0..rows).rev() {
            for col in (0..cols).rev() {
                let here = row * cols + col;
                let mut best = dist_m[here];
                if col + 1 < cols {
                    best = best.min(dist_m[here + 1] + step);
                }
                if row + 1 < rows {
                    best = best.min(dist_m[here + cols] + step);
                    if col + 1 < cols {
                        best = best.min(dist_m[here + cols + 1] + diag);
                    }
                    if col > 0 {
                        best = best.min(dist_m[here + cols - 1] + diag);
                    }
                }
                dist_m[here] = best;
            }
        }
        Some(Self {
            x0,
            z0,
            cell_m,
            cols,
            rows,
            dist_m,
        })
    }

    /// Distancia aproximada a la ruta en `(x, z)`; fuera del campo, la del borde más lo que se
    /// sale.
    pub(super) fn at(&self, x: f64, z: f64) -> f64 {
        let fx = (x - self.x0) / self.cell_m;
        let fz = (z - self.z0) / self.cell_m;
        let col = (fx.round() as isize).clamp(0, self.cols as isize - 1) as usize;
        let row = (fz.round() as isize).clamp(0, self.rows as isize - 1) as usize;
        let outside_x = (fx.clamp(0.0, self.cols as f64 - 1.0) - fx).abs() * self.cell_m;
        let outside_z = (fz.clamp(0.0, self.rows as f64 - 1.0) - fz).abs() * self.cell_m;
        f64::from(self.dist_m[row * self.cols + col]) + outside_x.hypot(outside_z)
    }
}

/// Número de árboles que se pueden gastar y cómo se reparten entre las fuentes.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(super) struct TreeBudget {
    pub max: usize,
    pub riparian: usize,
    pub forest_polygons: usize,
    pub roadside: usize,
    /// Árboles de la franja de monte pegada a la calzada (de la cuneta a unos 45 m).
    pub verge_wood: usize,
    /// Trees the aerial photo puts in the corridor of the route, which is what is seen from the
    /// driver's seat: they are spent first, with the photo as the only evidence.
    pub photo_wood: usize,
    /// Low mats of the corridor, with their own budget: they are what covers the ground between
    /// the trees and they take no trees away from the road.
    pub photo_scrub: usize,
    /// Tope de árboles de un solo polígono de bosque de OSM.
    pub per_polygon: usize,
}

/// Presupuesto de árboles: 2.800 como mínimo y hasta 34 veces más en un tramo largo o una caja
/// grande, para que el pasillo y el monte de al lado tengan arboleda en toda su longitud.
#[cfg(test)]
pub(super) fn tree_budget(
    mode: SolvedModeKind,
    route_length_m: f64,
    bbox: &BoundingBox,
) -> TreeBudget {
    tree_budget_scaled(mode, route_length_m, bbox, 1.0)
}

/// Upper bound of the per-length tree scale of a stage: 60 km at the same density per kilometre.
const ROUTE_TREE_SCALE_MAX: f64 = 34.0;

/// Trees of the base budget before the length and the density multiplier scale it.
pub(super) const TREE_BUDGET_BASE: f64 = 3_400.0;

/// Multiplier a free-roam box may reach: there every tree of the box can be in view at once, so
/// the cap is the one that matters. Sixteen is what a stage of 27 km gets.
pub(super) const FREE_ROAM_TREE_SCALE_MAX: f64 = 16.0;

/// Igual que [`tree_budget`], multiplicando el presupuesto por `density_multiplier`.
pub(super) fn tree_budget_scaled(
    mode: SolvedModeKind,
    route_length_m: f64,
    bbox: &BoundingBox,
    density_multiplier: f64,
) -> TreeBudget {
    const BASE: f64 = TREE_BUDGET_BASE;
    let mult = density_multiplier.clamp(0.25, 3.0);
    // A stage spends the same per kilometre whatever its length: the trees that cost frames are
    // the ones in view, and those are set by the density along the road, not by the total. With
    // the old cap of nine a 39 km stage got a third of the trees per kilometre of an 8 km one.
    // A free-roam box scales with its area and keeps the cap: there the total is what is drawn.
    let scale = if mode == SolvedModeKind::FreeRoam {
        (1.0 + bbox.width_m() * bbox.height_m() / 1.0e6 * 0.5)
            .clamp(1.0, FREE_ROAM_TREE_SCALE_MAX)
    } else {
        (1.0 + route_length_m / 1_000.0 * 0.55).clamp(1.0, ROUTE_TREE_SCALE_MAX)
    } * mult;
    let max = (BASE * scale).round() as usize;
    TreeBudget {
        max,
        // El soto de ribera gasta más que una hilera: tres filas por orilla, no una.
        riparian: (620.0 * scale).round() as usize,
        forest_polygons: (700.0 * scale).round() as usize,
        roadside: (1_400.0 * scale).round() as usize,
        // El monte junto a la calzada es lo que llena la vista desde el asiento: el reparto le da
        // más que a ninguna otra fuente, y el pasillo que recorre va de la cuneta a los 45 m.
        verge_wood: (3_800.0 * scale).round() as usize,
        // The trees the photo shows in the corridor go first, but they do not eat the woods the
        // map does bring and the horizon: three quarters of the total.
        photo_wood: (1_700.0 * scale).round() as usize,
        // The low mats count on their own, like the horizon: they are the ground layer of the corridor.
        photo_scrub: (1_000.0 * scale).round() as usize,
        per_polygon: (150.0 * (scale / mult).min(3.0) * mult).round() as usize,
    }
}

/// Probabilidad de poner un árbol en un bloque de bosque de la foto según su distancia a la
/// ruta: lleno junto a la carretera y cada vez más ralo hacia el monte lejano.
pub(super) fn forest_density_at(distance_m: f64) -> f64 {
    (1.0 - (distance_m - 120.0) / 900.0).clamp(0.10, 1.0)
}

/// Candidatos de la foto: un punto por bloque de bosque con una pequeña desviación estable,
/// ordenados de más cerca a más lejos de la ruta y filtrados por su densidad.
#[cfg(test)]
pub(super) fn forest_candidates(
    mask: &ForestMask,
    field: Option<&DistanceField>,
) -> Vec<[f64; 2]> {
    forest_candidates_scaled(mask, field, 1.0)
}

/// Igual que [`forest_candidates`], ajustando la densidad de bosque con `density_multiplier`.
pub(super) fn forest_candidates_scaled(
    mask: &ForestMask,
    field: Option<&DistanceField>,
    density_multiplier: f64,
) -> Vec<[f64; 2]> {
    let mult = density_multiplier.clamp(0.25, 3.0);
    let mut scored: Vec<(f64, [f64; 2])> = Vec::new();
    for block in mask.forest_blocks() {
        let jitter_x = (f64::from(tree_fraction(block[0], block[1], 0x1f2e_3d4c)) - 0.5) * BLOCK_M;
        let jitter_z = (f64::from(tree_fraction(block[0], block[1], 0x5a6b_7c8d)) - 0.5) * BLOCK_M;
        let point = [block[0] + jitter_x, block[1] + jitter_z];
        let distance = field.map_or(0.0, |f| f.at(point[0], point[1]));
        let keep = f64::from(tree_fraction(point[0], point[1], 0x9e37_79b9));
        let threshold = (forest_density_at(distance) * mult).clamp(0.0, 1.0);
        if keep < threshold {
            scored.push((distance, point));
        }
    }
    scored.sort_by(|a, b| a.0.total_cmp(&b.0));
    scored.into_iter().map(|(_, point)| point).collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    fn png_of(width: u32, height: u32, colour_at: impl Fn(u32, u32) -> [u8; 3]) -> Vec<u8> {
        let mut data = Vec::with_capacity((width * height * 3) as usize);
        for y in 0..height {
            for x in 0..width {
                data.extend_from_slice(&colour_at(x, y));
            }
        }
        let mut out = Vec::new();
        {
            let mut encoder = png::Encoder::new(&mut out, width, height);
            encoder.set_color(png::ColorType::Rgb);
            encoder.set_depth(png::BitDepth::Eight);
            let mut writer = encoder.write_header().expect("cabecera png");
            writer.write_image_data(&data).expect("datos png");
        }
        out
    }

    #[test]
    fn dark_green_is_forest_and_grey_shade_or_fields_are_not() {
        assert!(is_forest_colour(26.0, 28.0, 15.0), "pinar oscuro");
        assert!(is_forest_colour(40.0, 48.0, 30.0), "encinar oscuro");
        assert!(!is_forest_colour(94.0, 95.0, 79.0), "matorral claro");
        assert!(!is_forest_colour(50.0, 50.0, 56.0), "sombra gris azulada de una peña");
        assert!(!is_forest_colour(190.0, 170.0, 120.0), "campo de cereal");
        assert!(!is_forest_colour(30.0, 28.0, 40.0), "oscuro pero no verde");
    }

    fn tile_for(cell: (i32, i32), bytes: Vec<u8>) -> TerrainTileTexture {
        TerrainTileTexture {
            cell_x: cell.0,
            cell_z: cell.1,
            slot: TerrainTileSlot::WHOLE_CELL,
            material: terrain_tile_material_name(cell.0, cell.1, TerrainTileSlot::WHOLE_CELL),
            texture_name: "t.png".to_string(),
            tile_size_m: 400.0,
            bytes,
            plain: false,
            synthetic: false,
        }
    }

    fn pool() -> rayon::ThreadPool {
        rayon::ThreadPoolBuilder::new()
            .num_threads(2)
            .build()
            .expect("pool")
    }

    #[test]
    fn the_mask_follows_where_the_photo_is_dark_green() {
        // La mitad oeste de la loseta es pinar y la este, campo.
        let bytes = png_of(256, 256, |x, _| if x < 128 { [28, 34, 20] } else { [200, 180, 130] });
        let mask = ForestMask::from_tiles(&[tile_for((1, 2), bytes)], 400.0, &pool());
        assert!(!mask.is_empty());
        // La celda (1, 2) cubre x 400..800, z 800..1200.
        assert!(mask.is_forest(450.0, 1_000.0));
        assert!(!mask.is_forest(750.0, 1_000.0));
        // Fuera de las losetas con foto no hay bosque.
        assert!(!mask.is_forest(-100.0, -100.0));
        let fraction = mask.forest_fraction();
        assert!((0.45..=0.55).contains(&fraction), "fracción {fraction}");
        for block in mask.forest_blocks() {
            assert!(block[0] < 600.0 + 1.0, "un bloque de campo cuenta como bosque");
        }
    }

    #[test]
    fn horizon_tiles_are_not_read() {
        let bytes = png_of(64, 64, |_, _| [20, 30, 15]);
        let far = tile_for((terracorsa_road_solver::FAR_TILE_KEY_BASE + 1, 0), bytes);
        let mask = ForestMask::from_tiles(&[far], 400.0, &pool());
        assert!(mask.is_empty());
    }

    /// Painted ground is not a photo of any wood: a dark tile the painter made may not plant one
    /// forest where the stage has none.
    #[test]
    fn painted_ground_plants_no_forest() {
        let bytes = png_of(64, 64, |_, _| [20, 30, 15]);
        let mut tile = tile_for((1, 2), bytes);
        tile.synthetic = true;
        let mask = ForestMask::from_tiles(&[tile], 400.0, &pool());
        assert!(mask.is_empty());
    }

    #[test]
    fn distance_field_measures_the_distance_to_the_route() {
        let route: Vec<[f64; 2]> = (0..=100).map(|i| [f64::from(i) * 10.0, 0.0]).collect();
        let field = DistanceField::from_points(&route, 1_000.0, 16.0).expect("campo");
        assert!(field.at(500.0, 0.0) < 12.0);
        let at_300 = field.at(500.0, 300.0);
        assert!((280.0..=330.0).contains(&at_300), "{at_300}");
        let at_600 = field.at(500.0, -600.0);
        assert!((570.0..=640.0).contains(&at_600), "{at_600}");
        assert!(field.at(500.0, 5_000.0) > 1_000.0);
    }

    #[test]
    fn the_density_is_full_by_the_road_and_thin_far_away() {
        assert!((forest_density_at(0.0) - 1.0).abs() < 1e-9);
        assert!((forest_density_at(120.0) - 1.0).abs() < 1e-9);
        assert!(forest_density_at(500.0) < 0.7);
        assert!((forest_density_at(5_000.0) - 0.10).abs() < 1e-9);
    }

    #[test]
    fn candidates_come_closest_first_and_the_far_forest_is_thinned() {
        // Un pinar de 400 m de lado a 100 m de la ruta hacia el sur y otro a 1,5 km.
        let near = png_of(256, 256, |_, _| [26, 30, 18]);
        let route: Vec<[f64; 2]> = (0..=100).map(|i| [f64::from(i) * 10.0, 0.0]).collect();
        let field = DistanceField::from_points(&route, 2_000.0, 16.0).expect("campo");
        let tiles = [tile_for((0, 0), near.clone()), tile_for((0, 4), near)];
        let mask = ForestMask::from_tiles(&tiles, 400.0, &pool());
        let candidates = forest_candidates(&mask, Some(&field));
        assert!(!candidates.is_empty());
        let distances: Vec<f64> = candidates.iter().map(|p| field.at(p[0], p[1])).collect();
        assert!(distances.windows(2).all(|w| w[0] <= w[1] + 1e-9));
        let all_blocks = mask.forest_blocks().len();
        // Los dos pinares tienen los mismos bloques, pero el lejano queda mucho más ralo.
        let far_kept = candidates.iter().filter(|p| p[1] >= 1_600.0).count();
        let near_kept = candidates.len() - far_kept;
        assert!(near_kept > far_kept * 2, "cerca {near_kept}, lejos {far_kept}");
        assert!(candidates.len() < all_blocks);
    }

    #[test]
    fn there_is_no_road_between_the_end_of_a_street_and_the_start_of_the_next() {
        let streets = [[0.0, 0.0], [8.0, 0.0], [1_000.0, 0.0], [1_008.0, 0.0]];
        let field = DistanceField::from_streets(&streets, 12.0, 500.0, 16.0).expect("field");
        assert!(field.at(1_004.0, 0.0) < 16.0);
        assert!(field.at(500.0, 0.0) > 450.0, "{}", field.at(500.0, 0.0));
        let joined = DistanceField::from_points(&streets, 500.0, 16.0).expect("field");
        assert!(joined.at(500.0, 0.0) < 16.0);
    }

    #[test]
    fn the_budget_grows_with_the_route_and_with_the_box() {
        let bbox = BoundingBox::new(40.78, -4.02, 40.80, -3.99).expect("caja");
        let short = tree_budget(SolvedModeKind::RallyStage, 500.0, &bbox);
        let long = tree_budget(SolvedModeKind::RallyStage, 11_000.0, &bbox);
        assert!(short.max >= TREE_BUDGET_BASE as usize);
        assert!(long.max > short.max * 3);
        assert!(long.max <= (TREE_BUDGET_BASE * FREE_ROAM_TREE_SCALE_MAX) as usize);
        assert!(long.forest_polygons > short.forest_polygons);
        let free = tree_budget(SolvedModeKind::FreeRoam, 0.0, &bbox);
        assert!(free.max >= TREE_BUDGET_BASE as usize);
    }

    #[test]
    fn a_long_stage_gets_as_many_trees_per_kilometre_as_a_short_one() {
        let bbox = BoundingBox::new(40.78, -4.02, 40.80, -3.99).expect("caja");
        let per_km = |km: f64| tree_budget(SolvedModeKind::RallyStage, km * 1_000.0, &bbox).max as f64 / km;
        let (short, long) = (per_km(8.0), per_km(39.0));
        assert!(long > short * 0.8, "39 km: {long:.0} trees/km against {short:.0} on 8 km");
        // A free-roam box keeps its cap: there every tree of the box can be in view.
        let wide = BoundingBox::new(40.0, -4.5, 40.3, -4.1).expect("caja");
        assert!(
            tree_budget(SolvedModeKind::FreeRoam, 0.0, &wide).max
                <= (TREE_BUDGET_BASE * FREE_ROAM_TREE_SCALE_MAX) as usize
        );
    }

    #[test]
    fn block_info_distinguishes_dense_dark_woods_from_isolated_patches() {
        // West half dense dark pinewood, plus a single dark-green 8 m block at the east edge.
        let bytes = png_of(256, 256, |x, y| {
            if x < 128 {
                [24, 30, 18]
            } else if (200..206).contains(&x) && (120..126).contains(&y) {
                [38, 48, 30]
            } else {
                [200, 180, 130]
            }
        });
        let mask = ForestMask::from_tiles(&[tile_for((0, 0), bytes)], 400.0, &pool());
        let dense = mask.block_info(80.0, 200.0).expect("dense block");
        assert!(dense.is_forest);
        assert_eq!(dense.forest_neighbors, 8);
        assert!(dense.luminance < 40);

        let isolated = mask.block_info(316.0, 192.0).expect("isolated block");
        assert!(isolated.is_forest);
        assert!(isolated.forest_neighbors <= 2, "got {}", isolated.forest_neighbors);

        let field = mask.block_info(380.0, 200.0).expect("open field");
        assert!(!field.is_forest);
        assert!(field.luminance > 150);
    }

    #[test]
    fn the_photo_class_tells_pasture_from_scrub_earth_and_stone() {
        // Dark pinewood is scrub, not grass: the verge of a wood is leaf litter and bushes.
        assert_eq!(classify_ground(28.0, 34.0, 20.0, false), GroundClass::Scrub);
        // Fresh green pasture against the yellow-dry one.
        assert_eq!(classify_ground(96.0, 132.0, 62.0, false), GroundClass::Grass);
        assert_eq!(classify_ground(150.0, 148.0, 96.0, false), GroundClass::DryGrass);
        // Colourless blocks are stone, and a pale beige pasture is still grass.
        assert_eq!(classify_ground(150.0, 150.0, 152.0, false), GroundClass::Stone);
        assert_eq!(classify_ground(190.0, 180.0, 165.0, false), GroundClass::DryGrass);
        // Ploughed or trodden earth is red-dominant.
        assert_eq!(classify_ground(150.0, 118.0, 84.0, false), GroundClass::BareEarth);
        // The tree pass already called this block wood, whatever its colour reads like.
        assert_eq!(classify_ground(60.0, 52.0, 40.0, true), GroundClass::Scrub);
    }

    #[test]
    fn the_tile_read_keeps_the_class_of_each_block_of_the_photo() {
        // West half a green meadow, east half a grey yard.
        let bytes = png_of(128, 128, |x, _| {
            if x < 64 {
                [96, 132, 62]
            } else {
                [152, 150, 156]
            }
        });
        let mask = ForestMask::from_tiles(&[tile_for((0, 0), bytes)], 400.0, &pool());
        assert_eq!(mask.ground_class(100.0, 200.0), Some(GroundClass::Grass));
        assert_eq!(mask.ground_class(300.0, 200.0), Some(GroundClass::Stone));
        // Outside the tiles that carry a photo there is no class to read.
        assert_eq!(mask.ground_class(-50.0, -50.0), None);
    }
}
