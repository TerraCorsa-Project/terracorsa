// SPDX-License-Identifier: AGPL-3.0-or-later

//! What the aerial photo shows on every square metre beside the route: tree crown, scrub or open
//! ground.
//!
//! The forest mask of [`super::forest`] works in 8 m blocks and only calls wood what is nearly
//! black: that serves a dense pinewood, but in Mediterranean scrubland a lone pine crown, the
//! scrub and the rosemary are left out and the hillside comes out bare. This mask drops to three
//! metre cells and looks at the *texture* of the photo, not only at its colour: a crown is a dark
//! patch with fine grain in every direction, a ploughed field is parallel stripes with no patches,
//! and a slope in shadow is a smooth gradient, dark but without grain. That tells what grows from
//! what does not, without mistaking the shadow of the terrain for wood.
//!
//! The mask only decides what is drawn: it never touches the carriageway or the ground, and
//! everything it places is visual.

use std::collections::BTreeMap;

use terracorsa_ac_formats::decode_image_rgba8;
use terracorsa_road_solver::surface::mesh_guard::guarded;

use super::*;

/// Side (m) of a cell of the mask.
pub(super) const CELL_M: f64 = 3.0;

/// Half width (m) of the corridor whose photo is classified: the ground the driver can see from
/// the road, and the woods just behind it.
pub(super) const CORRIDOR_M: f64 = 420.0;

/// Radius (m) around the route the vegetation of a build is measured and drawn in.
pub(super) const CORRIDOR_MEASURE_M: f64 = 320.0;

/// Radius (m) of the local background each cell is compared against: what surrounds it decides
/// whether a dark patch is a crown or the whole hillside is like that.
const BACKGROUND_M: f64 = 36.0;

/// Least grain of a crown: mean absolute deviation of the luminance inside the cell.
const TREE_TEXTURE: f32 = 8.0;
/// Least grain of a patch of scrub.
const SHRUB_TEXTURE: f32 = 3.0;

/// Least gradient along the *less* marked direction: a crown has grain in both, a ploughed field
/// only in one.
const TREE_MIN_GRADIENT: f32 = 1.2;
const SHRUB_MIN_GRADIENT: f32 = 0.6;

/// Luminance up to which a grainy, green cell is the canopy of a tree (0-255). A crown in the sun
/// of the Mediterranean hills reads between 35 and 80; the scrub and the pasture are paler, which
/// is what tells a wood from a patch of bushes that want to look like one.
const TREE_MAX_LUMINANCE: f32 = 84.0;

/// Luminance up to which the grain of a cell is scrub and not stubble: past this it is dry grass,
/// which has its own cover and needs no bush on it.
const SCRUB_MAX_LUMINANCE: f32 = 140.0;

/// Grain from which a cell is bushes and not the stubble of a field, without asking how dark it is
/// against its surroundings: a hillside of scrub is scrub from one edge of the photo to the other,
/// and its own surroundings are scrub too.
const SHRUB_STRONG_TEXTURE: f32 = 6.0;

/// How much darker than its surroundings a patch of scrub has to be (0-255), or how dark it has to
/// be in absolute terms, for weaker grain to be bushes.
const SHRUB_DARKER: f32 = 4.0;
const DARK_SCRUB_LUMINANCE: f32 = 104.0;

/// Metres per pixel from which the photo has no grain left to read textures: the colour is all
/// that is left, as in the forest mask.
const COARSEST_M_PER_PX: f64 = 1.0;

/// What the photo shows on one cell.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub(super) enum VegClass {
    /// Tree crown: a dark patch with grain, or a closed pinewood.
    Tree,
    /// Scrub, rosemary or low brush: fine grain, green-brown tone, short of a crown.
    Shrub,
    /// Open ground: stubble, ploughed field, rock, asphalt or smooth shadow.
    Open,
}

/// One tile of the mask: its rectangle in local coordinates and the class of each cell.
struct VegTile {
    rect: [f64; 4],
    cols: usize,
    rows: usize,
    class: Vec<VegClass>,
}

/// Features of one cell, read from its pixels.
#[derive(Clone, Copy)]
struct CellFeatures {
    luminance: f32,
    red: f32,
    green: f32,
    blue: f32,
    /// Mean absolute deviation of the luminance inside the cell (grain).
    texture: f32,
    /// Mean gradient along each axis: a field has grain along one only.
    gradient_x: f32,
    gradient_z: f32,
}

impl VegTile {
    /// Reads the photo of one tile and classifies its [`CELL_M`] cells.
    fn from_image(rect: [f64; 4], bytes: &[u8]) -> Option<Self> {
        let (width, height, rgba) = decode_image_rgba8(bytes).ok()?;
        if width == 0 || height == 0 {
            return None;
        }
        let tile_m = (rect[2] - rect[0]).max(1.0);
        let metres_per_pixel = tile_m / f64::from(width);
        let cell_px = ((CELL_M / metres_per_pixel).ceil() as u32).max(1);
        let cols = (width / cell_px).max(1) as usize;
        let rows = (height / cell_px).max(1) as usize;
        let fine = metres_per_pixel <= COARSEST_M_PER_PX;
        let mut features = vec![
            CellFeatures {
                luminance: 128.0,
                red: 128.0,
                green: 128.0,
                blue: 128.0,
                texture: 0.0,
                gradient_x: 0.0,
                gradient_z: 0.0,
            };
            cols * rows
        ];
        for row in 0..rows {
            let y0 = (row as u32) * cell_px;
            let y1 = ((row as u32 + 1) * cell_px).min(height);
            for col in 0..cols {
                let x0 = (col as u32) * cell_px;
                let x1 = ((col as u32 + 1) * cell_px).min(width);
                features[row * cols + col] = cell_features(&rgba, width, x0, y0, x1, y1, fine);
            }
        }
        let background = background_luminance(&features, cols, rows);
        let mut class = vec![VegClass::Open; cols * rows];
        for idx in 0..class.len() {
            class[idx] = classify_cell(features[idx], background[idx]);
        }
        Some(Self {
            rect,
            cols,
            rows,
            class,
        })
    }

    fn contains(&self, x: f64, z: f64) -> bool {
        let [x0, z0, x1, z1] = self.rect;
        x >= x0 && x < x1 && z >= z0 && z < z1
    }

    fn class_at(&self, x: f64, z: f64) -> Option<VegClass> {
        let [x0, z0, x1, z1] = self.rect;
        if !self.contains(x, z) {
            return None;
        }
        let col = ((((x - x0) / (x1 - x0)) * self.cols as f64) as usize).min(self.cols - 1);
        let row = ((((z - z0) / (z1 - z0)) * self.rows as f64) as usize).min(self.rows - 1);
        Some(self.class[row * self.cols + col])
    }

    /// Centre of every cell of the wanted class, in the stable order of the grid.
    fn cells_of(&self, wanted: VegClass, out: &mut Vec<[f64; 2]>) {
        let [x0, z0, x1, z1] = self.rect;
        let dx = (x1 - x0) / self.cols as f64;
        let dz = (z1 - z0) / self.rows as f64;
        for row in 0..self.rows {
            for col in 0..self.cols {
                if self.class[row * self.cols + col] == wanted {
                    out.push([
                        x0 + (col as f64 + 0.5) * dx,
                        z0 + (row as f64 + 0.5) * dz,
                    ]);
                }
            }
        }
    }
}

/// Features of the cell `(x0..x1, y0..y1)` of the photo.
///
/// A sharp photo is read pixel by pixel for its grain; a photo coarser than the cell leaves only
/// the mean colour, which is what [`classify_cell`] looks at when there is no grain.
fn cell_features(
    rgba: &[u8],
    width: u32,
    x0: u32,
    y0: u32,
    x1: u32,
    y1: u32,
    fine: bool,
) -> CellFeatures {
    let mut sum = [0.0_f32; 4];
    let mut count = 0.0_f32;
    for y in y0..y1 {
        for x in x0..x1 {
            let at = ((y * width + x) * 4) as usize;
            let (r, g, b) = (
                f32::from(rgba[at]),
                f32::from(rgba[at + 1]),
                f32::from(rgba[at + 2]),
            );
            sum[0] += r;
            sum[1] += g;
            sum[2] += b;
            sum[3] += 0.2126 * r + 0.7152 * g + 0.0722 * b;
            count += 1.0;
        }
    }
    if count <= 0.0 {
        return CellFeatures {
            luminance: 0.0,
            red: 0.0,
            green: 0.0,
            blue: 0.0,
            texture: 0.0,
            gradient_x: 0.0,
            gradient_z: 0.0,
        };
    }
    let mean_lum = sum[3] / count;
    let mut features = CellFeatures {
        luminance: mean_lum,
        red: sum[0] / count,
        green: sum[1] / count,
        blue: sum[2] / count,
        texture: 0.0,
        gradient_x: 0.0,
        gradient_z: 0.0,
    };
    let side = (x1 - x0).max(1);
    let tall = (y1 - y0).max(1);
    if !fine || side < 2 || tall < 2 {
        return features;
    }
    let mut texture = 0.0_f32;
    let mut gradient_x = 0.0_f32;
    let mut gradient_z = 0.0_f32;
    let mut samples = 0.0_f32;
    for y in y0..y1 {
        for x in x0..x1 {
            let lum = pixel_luminance(rgba, width, x, y);
            texture += (lum - mean_lum).abs();
            if x + 1 < x1 {
                gradient_x += (pixel_luminance(rgba, width, x + 1, y) - lum).abs();
            }
            if y + 1 < y1 {
                gradient_z += (pixel_luminance(rgba, width, x, y + 1) - lum).abs();
            }
            samples += 1.0;
        }
    }
    if samples > 0.0 {
        features.texture = texture / samples;
    }
    features.gradient_x = gradient_x / ((side.saturating_sub(1)).max(1) as f32 * tall as f32);
    features.gradient_z = gradient_z / (side as f32 * (tall.saturating_sub(1)).max(1) as f32);
    features
}

#[inline]
fn pixel_luminance(rgba: &[u8], width: u32, x: u32, y: u32) -> f32 {
    let at = ((y * width + x) * 4) as usize;
    0.2126 * f32::from(rgba[at]) + 0.7152 * f32::from(rgba[at + 1]) + 0.0722 * f32::from(rgba[at + 2])
}

/// Mean luminance of what surrounds each cell, over a square of [`BACKGROUND_M`].
fn background_luminance(features: &[CellFeatures], cols: usize, rows: usize) -> Vec<f32> {
    let radius = ((BACKGROUND_M / CELL_M).round() as isize).max(1);
    let mut out = vec![0.0_f32; cols * rows];
    for row in 0..rows {
        for col in 0..cols {
            let mut sum = 0.0_f32;
            let mut count = 0.0_f32;
            let r0 = (row as isize - radius).max(0) as usize;
            let r1 = ((row as isize + radius) as usize).min(rows - 1);
            let c0 = (col as isize - radius).max(0) as usize;
            let c1 = ((col as isize + radius) as usize).min(cols - 1);
            for r in r0..=r1 {
                for c in c0..=c1 {
                    sum += features[r * cols + c].luminance;
                    count += 1.0;
                }
            }
            out[row * cols + col] = sum / count.max(1.0);
        }
    }
    out
}

/// Class of a cell from its features and the luminance of its surroundings.
///
/// A crown is a dark patch with fine grain in both directions; scrub has the same grain but paler
/// and less dark; a ploughed field has grain along one direction only, and the shadow of the
/// terrain has hardly any grain at all.
fn classify_cell(cell: CellFeatures, background: f32) -> VegClass {
    let green = cell.green >= 0.92 * cell.red && cell.green >= 1.02 * cell.blue;
    // Rows of a ploughed field run one way: the least grainy direction gives them away.
    let striped = cell.gradient_x.max(cell.gradient_z) >= 2.2 * cell.gradient_x.min(cell.gradient_z).max(0.5);
    if cell.texture <= 0.0 {
        // A photo coarser than the cell: only the colour is left, as in the forest mask.
        if cell.luminance < TREE_MAX_LUMINANCE && green {
            return VegClass::Tree;
        }
        return VegClass::Open;
    }
    let isotropic = cell.gradient_x.min(cell.gradient_z) >= TREE_MIN_GRADIENT;
    if green
        && !striped
        && cell.texture >= TREE_TEXTURE
        && isotropic
        && cell.luminance <= TREE_MAX_LUMINANCE
    {
        return VegClass::Tree;
    }
    let darker = background - cell.luminance;
    let scrub_gradient = cell.gradient_x.min(cell.gradient_z) >= SHRUB_MIN_GRADIENT;
    if green
        && !striped
        && cell.texture >= SHRUB_TEXTURE
        && scrub_gradient
        && cell.luminance <= SCRUB_MAX_LUMINANCE
        && (cell.texture >= SHRUB_STRONG_TEXTURE
            || darker >= SHRUB_DARKER
            || cell.luminance <= DARK_SCRUB_LUMINANCE)
    {
        return VegClass::Shrub;
    }
    VegClass::Open
}

/// Where the photo shows crowns and scrub, in cells of [`CELL_M`].
#[derive(Default)]
pub(super) struct VegetationMask {
    cell_m: f64,
    tiles: BTreeMap<(i32, i32), Vec<VegTile>>,
}

impl VegetationMask {
    /// Reads the photo of the tiles that fall inside the corridor of `corridor_m` metres around
    /// the route and classifies their cells.
    ///
    /// `distance` is the distance from a point to the route; a tile that lies entirely outside the
    /// corridor is not even decoded, which keeps the cost tied to the length of the route and not
    /// to the size of the box.
    pub(super) fn from_tiles(
        tiles: &[TerrainTileTexture],
        cell_m: f64,
        corridor_m: f64,
        distance: &(dyn Fn(f64, f64) -> f64 + Sync),
        pool: &rayon::ThreadPool,
    ) -> Self {
        use rayon::prelude::*;
        let cell_m = cell_m.max(CELL_M);
        let decoded: Vec<((i32, i32), Option<VegTile>)> = pool.install(|| {
            tiles
                .par_iter()
                // Painted ground is not a photo of anything: it may not place scrub either.
                .filter(|tile| {
                    tile.cell_x < terracorsa_road_solver::FAR_TILE_KEY_BASE && !tile.synthetic
                })
                .map(|tile| {
                    let [x0, z0, x1, z1] =
                        tile.slot.local_rect(tile.cell_x, tile.cell_z, cell_m);
                    let margin = (x1 - x0).hypot(z1 - z0);
                    let nearest = [
                        distance(x0, z0),
                        distance(x1, z0),
                        distance(x0, z1),
                        distance(x1, z1),
                    ]
                    .into_iter()
                    .fold(f64::INFINITY, f64::min);
                    let beside = nearest <= corridor_m + margin;
                    // A photo that the decoder chokes on costs this tile's mask, not the build.
                    let veg = beside
                        .then(|| {
                            guarded(|| VegTile::from_image([x0, z0, x1, z1], &tile.bytes))
                                .ok()
                                .flatten()
                        })
                        .flatten();
                    ((tile.cell_x, tile.cell_z), veg)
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

    pub(super) fn is_empty(&self) -> bool {
        self.tiles.is_empty()
    }

    /// Class the photo shows at `(x, z)`, `None` where there is no photo.
    pub(super) fn class_at(&self, x: f64, z: f64) -> Option<VegClass> {
        let cell = (
            (x / self.cell_m).floor() as i32,
            (z / self.cell_m).floor() as i32,
        );
        self.tiles
            .get(&cell)?
            .iter()
            .find_map(|tile| tile.class_at(x, z))
    }

    /// Centres of the cells of class `wanted` within `max_m` of the route, closest first.
    pub(super) fn cells(
        &self,
        wanted: VegClass,
        max_m: f64,
        distance: &(dyn Fn(f64, f64) -> f64 + Sync),
    ) -> Vec<[f64; 2]> {
        let mut out = Vec::new();
        for tiles in self.tiles.values() {
            for tile in tiles {
                tile.cells_of(wanted, &mut out);
            }
        }
        let mut scored: Vec<(f64, [f64; 2])> = out
            .into_iter()
            // Two photos may cover the same ground (the whole cell and one of its quarters): the
            // class of the point decides which one is read, as everywhere else in the build.
            .filter(|point| self.class_at(point[0], point[1]) == Some(wanted))
            .map(|point| (distance(point[0], point[1]), point))
            .filter(|(d, _)| *d <= max_m)
            .collect();
        scored.sort_by(|a, b| a.0.total_cmp(&b.0).then(a.1[0].total_cmp(&b.1[0])).then(a.1[1].total_cmp(&b.1[1])));
        scored.into_iter().map(|(_, point)| point).collect()
    }

    /// Fraction of cells of each class within `max_m` of the route, for the log.
    pub(super) fn fractions(
        &self,
        max_m: f64,
        distance: &(dyn Fn(f64, f64) -> f64 + Sync),
    ) -> [f64; 3] {
        let mut counts = [0_usize; 3];
        let mut total = 0_usize;
        for tiles in self.tiles.values() {
            for tile in tiles {
                let [x0, z0, x1, z1] = tile.rect;
                let dx = (x1 - x0) / tile.cols as f64;
                let dz = (z1 - z0) / tile.rows as f64;
                for row in 0..tile.rows {
                    for col in 0..tile.cols {
                        let x = x0 + (col as f64 + 0.5) * dx;
                        let z = z0 + (row as f64 + 0.5) * dz;
                        if distance(x, z) > max_m {
                            continue;
                        }
                        total += 1;
                        match tile.class[row * tile.cols + col] {
                            VegClass::Tree => counts[0] += 1,
                            VegClass::Shrub => counts[1] += 1,
                            VegClass::Open => counts[2] += 1,
                        }
                    }
                }
            }
        }
        if total == 0 {
            return [0.0; 3];
        }
        [
            counts[0] as f64 / total as f64,
            counts[1] as f64 / total as f64,
            counts[2] as f64 / total as f64,
        ]
    }
}

/// What was painted on the plan: the class of the photo or a plant the generator placed.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(super) enum PlanDot {
    Tree,
    Shrub,
}

/// Paints a plan of the mask along the route with the trees and the mats the generator placed
/// drawn on top of it, so the photo and what grows in the `.kn5` can be compared at a glance.
pub(super) fn write_plan_png(
    path: &Path,
    mask: &VegetationMask,
    route: &[[f64; 2]],
    dots: &[([f64; 2], PlanDot)],
    max_m: f64,
) -> std::io::Result<()> {
    let mut min_x = f64::INFINITY;
    let mut max_x = f64::NEG_INFINITY;
    let mut min_z = f64::INFINITY;
    let mut max_z = f64::NEG_INFINITY;
    for p in route {
        min_x = min_x.min(p[0]);
        max_x = max_x.max(p[0]);
        min_z = min_z.min(p[1]);
        max_z = max_z.max(p[1]);
    }
    if !min_x.is_finite() || !min_z.is_finite() {
        return Err(std::io::Error::new(
            std::io::ErrorKind::InvalidInput,
            "the route has no points",
        ));
    }
    min_x -= max_m;
    min_z -= max_m;
    max_x += max_m;
    max_z += max_m;
    let span_x = (max_x - min_x).max(1.0);
    let span_z = (max_z - min_z).max(1.0);
    let scale = (2400.0 / span_x.max(span_z)).clamp(0.05, 4.0);
    let width = ((span_x * scale).round() as u32).clamp(8, 4000);
    let height = ((span_z * scale).round() as u32).clamp(8, 4000);
    let mut rgb = vec![0_u8; (width * height * 3) as usize];
    for pixel in rgb.chunks_exact_mut(3) {
        pixel.copy_from_slice(&[248, 248, 248]);
    }
    let to_pixel = |x: f64, z: f64| -> (i64, i64) {
        (
            ((x - min_x) * scale).round() as i64,
            ((z - min_z) * scale).round() as i64,
        )
    };
    let mut put = |px: i64, py: i64, colour: [u8; 3]| {
        if px < 0 || py < 0 || px >= i64::from(width) || py >= i64::from(height) {
            return;
        }
        let at = ((py as u32 * width + px as u32) * 3) as usize;
        rgb[at..at + 3].copy_from_slice(&colour);
    };
    let opaque = |kind: PlanDot| match kind {
        PlanDot::Tree => [222, 48, 32],
        PlanDot::Shrub => [240, 150, 26],
    };
    // The cells of the photo, each one a block of the size it covers on the ground.
    // Round up, so the blocks of neighbouring cells meet instead of leaving a white grid.
    let block = (CELL_M * scale).ceil().max(1.0) as i64;
    for tiles in mask.tiles.values() {
        for tile in tiles {
            let [x0, z0, x1, z1] = tile.rect;
            let dx = (x1 - x0) / tile.cols as f64;
            let dz = (z1 - z0) / tile.rows as f64;
            for row in 0..tile.rows {
                for col in 0..tile.cols {
                    let colour = match tile.class[row * tile.cols + col] {
                        VegClass::Tree => [24, 78, 34],
                        VegClass::Shrub => [122, 148, 62],
                        VegClass::Open => continue,
                    };
                    let (px, py) = to_pixel(x0 + col as f64 * dx, z0 + row as f64 * dz);
                    for oy in 0..block {
                        for ox in 0..block {
                            put(px + ox, py + oy, colour);
                        }
                    }
                }
            }
        }
    }
    for pair in route.windows(2) {
        let (x0, y0) = to_pixel(pair[0][0], pair[0][1]);
        let (x1, y1) = to_pixel(pair[1][0], pair[1][1]);
        let steps = ((x1 - x0).abs().max((y1 - y0).abs())).max(1);
        for step in 0..=steps {
            let t = step as f64 / steps as f64;
            let px = x0 + ((x1 - x0) as f64 * t) as i64;
            let py = y0 + ((y1 - y0) as f64 * t) as i64;
            put(px, py, [20, 20, 20]);
        }
    }
    let dot = (scale * 1.6).round().max(2.0) as i64;
    for (point, kind) in dots {
        let (px, py) = to_pixel(point[0], point[1]);
        let colour = opaque(*kind);
        for oy in -dot..=dot {
            for ox in -dot..=dot {
                put(px + ox, py + oy, colour);
            }
        }
    }
    if let Some(parent) = path.parent() {
        let _ = std::fs::create_dir_all(parent);
    }
    let png = terracorsa_core_geo::providers::ortho::encode_png_rgb(&rgb, width, height)
        .map_err(|error| std::io::Error::other(format!("{error}")))?;
    std::fs::write(path, png)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Side (m) of the synthetic tiles of these tests: one pixel per metre.
    const TILE_M: f64 = 240.0;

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
            let mut writer = encoder.write_header().expect("png header");
            writer.write_image_data(&data).expect("png data");
        }
        out
    }

    /// Deterministic value in `[0, 1)` from pixel coordinates.
    fn noise(x: u32, y: u32, salt: u32) -> f32 {
        let mut h = x
            .wrapping_mul(0x9e37_79b9)
            .wrapping_add(y.wrapping_mul(0x85eb_ca6b))
            ^ salt.wrapping_mul(0xc2b2_ae35);
        h ^= h >> 13;
        h = h.wrapping_mul(0x27d4_eb2d);
        h ^= h >> 15;
        (h & 0xFFFF) as f32 / 65_536.0
    }

    fn tile_for(cell: (i32, i32), bytes: Vec<u8>) -> TerrainTileTexture {
        TerrainTileTexture {
            cell_x: cell.0,
            cell_z: cell.1,
            slot: TerrainTileSlot::WHOLE_CELL,
            material: terrain_tile_material_name(cell.0, cell.1, TerrainTileSlot::WHOLE_CELL),
            texture_name: "t.png".to_string(),
            tile_size_m: TILE_M as f32,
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

    fn no_distance(_x: f64, _z: f64) -> f64 {
        0.0
    }

    fn mask_of(bytes: Vec<u8>) -> VegetationMask {
        VegetationMask::from_tiles(&[tile_for((0, 0), bytes)], TILE_M, 400.0, &no_distance, &pool())
    }

    /// Bright dry pasture with a patch of pine crowns in its middle: dark against the grass, with
    /// the bright gaps between needles the eye reads from above.
    fn crowns_on_pasture() -> Vec<u8> {
        png_of(240, 240, |x, y| {
            let inside = (90..150).contains(&x) && (90..150).contains(&y);
            if inside {
                // Needles in shadow next to needles catching the light: a crown is a dark patch
                // with deep grain, not a flat tone.
                let value = if noise(x, y, 11) < 0.5 { 22.0 } else { 74.0 };
                let value = value + noise(x, y, 17) * 10.0;
                [(value * 0.80) as u8, (value * 1.15) as u8, (value * 0.62) as u8]
            } else {
                let value = 178.0 + noise(x, y, 7) * 12.0;
                [value as u8, (value * 0.95) as u8, (value * 0.62) as u8]
            }
        })
    }

    #[test]
    fn the_mask_calls_only_the_crowns_under_trees() {
        let mask = mask_of(crowns_on_pasture());
        assert!(!mask.is_empty());
        // Inside the patch of crowns.
        for (x, z) in [(95.0, 95.0), (119.0, 119.0), (145.0, 145.0), (100.0, 140.0)] {
            assert_eq!(
                mask.class_at(x, z),
                Some(VegClass::Tree),
                "the photo shows crowns at {x},{z}"
            );
        }
        // Outside it: dry pasture, not a tree.
        for (x, z) in [
            (20.0, 20.0),
            (210.0, 30.0),
            (30.0, 200.0),
            (119.0, 20.0),
            (220.0, 220.0),
        ] {
            assert_eq!(
                mask.class_at(x, z),
                Some(VegClass::Open),
                "dry pasture at {x},{z} must stay open"
            );
        }
        let fractions = mask.fractions(TILE_M, &no_distance);
        assert!(
            (0.04..0.10).contains(&fractions[0]),
            "the patch is a sixteenth of the tile, got {:.2} of trees",
            fractions[0]
        );
        assert!(fractions[2] > 0.7, "most of the tile is open pasture");
    }

    #[test]
    fn a_patch_of_scrub_is_low_scrub_and_not_a_wood() {
        // A patch of scrub on pasture: greener than the grass, paler than a crown, with the fine
        // grain of bushes and gaps between them.
        let bytes = png_of(240, 240, |x, y| {
            let inside = (70..170).contains(&x) && (70..170).contains(&y);
            if inside {
                // Bushes about a metre across, with the bare ground of the hillside showing
                // between them: paler than a crown and without its deep shadow.
                let bush = noise(x / 2, y / 2, 23) > 0.45;
                let value = if bush { 100.0 } else { 128.0 } + noise(x, y, 29) * 8.0;
                [(value * 0.86) as u8, (value * 0.98) as u8, (value * 0.68) as u8]
            } else {
                let value = 186.0 + noise(x, y, 7) * 8.0;
                [value as u8, (value * 0.96) as u8, (value * 0.66) as u8]
            }
        });
        let mask = mask_of(bytes);
        assert_eq!(mask.class_at(120.0, 120.0), Some(VegClass::Shrub));
        assert_eq!(mask.class_at(20.0, 20.0), Some(VegClass::Open));
        let fractions = mask.fractions(TILE_M, &no_distance);
        assert!(
            fractions[1] > 0.05,
            "the scrub patch must be read as scrub, got {:.2}",
            fractions[1]
        );
        assert!(
            fractions[0] < 0.05,
            "and not as wood, got {:.2} of trees",
            fractions[0]
        );
    }

    #[test]
    fn a_ploughed_field_is_open_however_dark_its_furrows() {
        // Furrows every 4 m, all of them the same: dark stripes one way, nothing across. Dark
        // enough to pass for a crown on its colour alone, so only the stripes give it away.
        let bytes = png_of(240, 240, |x, y| {
            let furrow = (x / 8) % 2 == 0;
            let grain = noise(x, y, 3) * 8.0;
            if furrow {
                [(52.0 + grain) as u8, (58.0 + grain) as u8, (30.0 + grain) as u8]
            } else {
                [(74.0 + grain) as u8, (80.0 + grain) as u8, (44.0 + grain) as u8]
            }
        });
        let mask = mask_of(bytes);
        let fractions = mask.fractions(TILE_M, &no_distance);
        assert!(
            fractions[0] < 0.02,
            "a ploughed field must grow no trees, got {:.2}",
            fractions[0]
        );
        assert!(
            fractions[1] < 0.10,
            "nor low scrub, got {:.2} of the field as scrub",
            fractions[1]
        );
    }

    #[test]
    fn one_shadowed_slope_is_not_a_wood() {
        // A slope going gently into shadow, all of it, with the faint grain of a photo and no
        // patches darker than their surroundings.
        let bytes = png_of(240, 240, |x, y| {
            let shade = 165.0 - 0.32 * (x as f32) - 0.22 * (y as f32);
            let grain = noise(x, y, 5) * 9.0 - 4.5;
            let value = shade + grain;
            [(value * 0.98) as u8, (value * 1.04) as u8, (value * 0.92) as u8]
        });
        let mask = mask_of(bytes);
        let fractions = mask.fractions(TILE_M, &no_distance);
        assert!(
            fractions[0] < 0.05,
            "a smooth shadow must not grow a wood, got {:.2} of trees",
            fractions[0]
        );
        assert!(
            fractions[0] + fractions[1] < 0.15,
            "nor scrub, got {:.2} of vegetation",
            fractions[0] + fractions[1]
        );
    }

    #[test]
    fn the_same_photo_always_gives_the_same_mask() {
        let bytes = crowns_on_pasture();
        let one = mask_of(bytes.clone());
        let again = mask_of(bytes);
        let mut first: Vec<([f64; 2], Option<VegClass>)> = Vec::new();
        let mut second: Vec<([f64; 2], Option<VegClass>)> = Vec::new();
        let mut x = 1.5;
        while x < TILE_M {
            let mut z = 1.5;
            while z < TILE_M {
                first.push(([x, z], one.class_at(x, z)));
                second.push(([x, z], again.class_at(x, z)));
                z += 3.0;
            }
            x += 3.0;
        }
        assert_eq!(first, second, "the mask must not change between runs");
        assert!(first.iter().any(|(_, class)| *class == Some(VegClass::Tree)));
    }

    #[test]
    fn cells_come_closest_first_and_only_inside_the_corridor() {
        let bytes = png_of(240, 240, |x, y| {
            let inside = (90..150).contains(&x) && (90..150).contains(&y);
            if inside {
                [30, 40, 22]
            } else {
                [186, 178, 120]
            }
        });
        let mask = mask_of(bytes);
        let route: Vec<[f64; 2]> = (0..=24).map(|i| [f64::from(i) * 10.0, 0.0]).collect();
        let distance = |x: f64, z: f64| -> f64 {
            let mut best = f64::INFINITY;
            for pair in route.windows(2) {
                let d = super::super::point_segment_distance_sq(x, z, pair[0], pair[1]);
                best = best.min(d);
            }
            best.sqrt()
        };
        let near = mask.cells(VegClass::Tree, 200.0, &distance);
        assert!(!near.is_empty(), "the patch is inside the corridor");
        let distances: Vec<f64> = near.iter().map(|p| distance(p[0], p[1])).collect();
        assert!(
            distances.windows(2).all(|w| w[0] <= w[1] + 1e-9),
            "cells must come closest first"
        );
        let far = mask.cells(VegClass::Tree, 50.0, &distance);
        assert!(far.len() < near.len(), "the corridor has to cut the far cells");
        assert!(far.iter().all(|p| distance(p[0], p[1]) <= 50.0));
    }

    #[test]
    fn a_coarse_photo_is_read_by_colour_and_a_far_tile_is_skipped() {
        // A photo four times coarser than a cell has no grain left: only a very dark, green tile
        // is wood, and everything else is open.
        let bytes = png_of(60, 60, |x, _| {
            if x < 30 {
                [26, 30, 18]
            } else {
                [170, 150, 96]
            }
        });
        let mask = VegetationMask::from_tiles(
            &[tile_for((0, 0), bytes)],
            240.0,
            400.0,
            &no_distance,
            &pool(),
        );
        assert_eq!(mask.class_at(20.0, 100.0), Some(VegClass::Tree));
        assert_eq!(mask.class_at(200.0, 100.0), Some(VegClass::Open));
        // A tile the corridor never reaches is not even decoded.
        let far = VegetationMask::from_tiles(
            &[tile_for((0, 0), crowns_on_pasture())],
            240.0,
            400.0,
            &|_x: f64, _z: f64| 5_000.0,
            &pool(),
        );
        assert!(far.is_empty());
    }
}
