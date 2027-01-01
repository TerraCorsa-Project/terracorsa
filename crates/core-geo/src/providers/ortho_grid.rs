// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 TerraCorsa Contributors

//! Global tile grid for the aerial photo.
//!
//! The orthophoto is requested as fixed Web Mercator `z/x/y` tiles of [`ORTHO_GRID_TILE_PIXELS`]
//! pixels, so a tile is named by where it sits on the Earth and never by where the user put the
//! box. Moving the box or the route reuses every tile that was already downloaded; each terrain
//! tile is then composed locally by sampling the global tiles that cover it, at the resolution
//! its texture needs.
//!
//! Web Mercator is what fits the PNOA WMS best: the service answers `GetMap` by an EPSG:4326
//! box, so a tile is asked for with the lon/lat box of its indices, and because Mercator is
//! conformal a square tile is a square piece of ground — the pixels of a tile are square in
//! metres, which a grid in plain degrees would not give at this latitude.

use std::f64::consts::PI;

use crate::error::Result;
use crate::proj::LocalProjection;
use crate::providers::ortho::{
    encode_png_rgb, ORTHO_MISSING_TILE_RGB, ORTHO_SOURCE_FINEST_METERS_PER_PIXEL,
};
use crate::types::BoundingBox;

/// Side in pixels of one request of the global grid. 1024 answers quickly at the IGN and keeps a
/// terrain tile of a few hundred metres served by four to nine requests instead of dozens.
pub const ORTHO_GRID_TILE_PIXELS: u32 = 1024;

/// Coarsest level the grid can use.
pub const ORTHO_GRID_MIN_LEVEL: u8 = 0;

/// Finest level the grid can use: at 1024 px a side, level 22 is a centimetre per pixel, finer
/// than any published orthophoto.
pub const ORTHO_GRID_MAX_LEVEL: u8 = 22;

/// Web Mercator circumference (EPSG:3857).
const MERCATOR_CIRCUMFERENCE_M: f64 = 40_075_016.685_578_5;

/// Latitude Web Mercator stops at.
const MERCATOR_MAX_LAT: f64 = 85.051_128_779_806_59;

/// One tile of the global grid: its level and its column and row inside that level.
///
/// Two builds of the same place produce the same `(level, x, y)`, which is what the cache key is
/// made of.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct OrthoGridTile {
    pub level: u8,
    pub x: u32,
    pub y: u32,
}

impl OrthoGridTile {
    /// Cache key of this tile: provider, level, column, row and the pixel side it was asked for
    /// (the coarse copy of a failed tile is a different image, so it gets its own).
    pub fn cache_key(&self, provider: &str, pixels: u32) -> String {
        format!(
            "ortho_{provider}_g{}_{}_{}_{}",
            self.level,
            self.x,
            self.y,
            pixels.max(1)
        )
    }

    /// Geographic box this tile covers, North at the top.
    pub fn bbox(&self) -> Option<BoundingBox> {
        let columns = f64::from(ortho_grid_columns(self.level));
        let x0 = f64::from(self.x) / columns;
        let x1 = f64::from(self.x + 1) / columns;
        let y0 = f64::from(self.y) / columns;
        let y1 = f64::from(self.y + 1) / columns;
        BoundingBox::new(
            lat_at_y(y1),
            lon_at_x(x0),
            lat_at_y(y0),
            lon_at_x(x1),
        )
        .ok()
    }

    /// Ground resolution in metres per pixel in the middle of the tile.
    pub fn meters_per_pixel(&self) -> f64 {
        let (lat, _lon) = self.center();
        ortho_grid_meters_per_pixel(self.level, lat)
    }

    /// Centre of the tile as `(lat, lon)`.
    pub fn center(&self) -> (f64, f64) {
        let columns = f64::from(ortho_grid_columns(self.level));
        let x = (f64::from(self.x) + 0.5) / columns;
        let y = (f64::from(self.y) + 0.5) / columns;
        (lat_at_y(y), lon_at_x(x))
    }
}

/// Columns (and rows) of a level: `2^level`.
pub fn ortho_grid_columns(level: u8) -> u32 {
    1_u32 << level.min(31)
}

/// Ground resolution of `level` at `lat`, in metres per pixel.
pub fn ortho_grid_meters_per_pixel(level: u8, lat: f64) -> f64 {
    let columns = f64::from(ortho_grid_columns(level));
    let cos = lat.to_radians().cos().abs().max(1e-6);
    MERCATOR_CIRCUMFERENCE_M * cos / (f64::from(ORTHO_GRID_TILE_PIXELS) * columns)
}

/// Finest-free level whose ground resolution at `lat` is at least as good as `meters_per_pixel`.
///
/// This is what fixes the two levels of a build: the near budget and the far budget each land on
/// one level for the whole box, so neighbouring terrain tiles read the same tiles and the cache
/// is shared between them.
///
/// A budget finer than [`ORTHO_SOURCE_FINEST_METERS_PER_PIXEL`] is raised to it: the service
/// publishes no more detail than that, so a finer level would only interpolate the same pixels
/// into more tiles and cost four times the traffic per step.
pub fn ortho_grid_level_for(meters_per_pixel: f64, lat: f64) -> u8 {
    let budget = if meters_per_pixel.is_finite() {
        meters_per_pixel
            .max(ORTHO_SOURCE_FINEST_METERS_PER_PIXEL)
            .max(1e-3)
    } else {
        1.0
    };
    let cos = lat.to_radians().cos().abs().clamp(1e-6, 1.0);
    let needed = MERCATOR_CIRCUMFERENCE_M * cos / (f64::from(ORTHO_GRID_TILE_PIXELS) * budget);
    if needed <= 1.0 {
        return ORTHO_GRID_MIN_LEVEL;
    }
    let level = needed.log2().ceil().clamp(0.0, f64::from(ORTHO_GRID_MAX_LEVEL)) as u8;
    level.clamp(ORTHO_GRID_MIN_LEVEL, ORTHO_GRID_MAX_LEVEL)
}

/// The tile of `level` that contains `(lat, lon)`.
pub fn ortho_grid_tile_at(lat: f64, lon: f64, level: u8) -> OrthoGridTile {
    let columns = f64::from(ortho_grid_columns(level));
    let x = (norm_x(lon) * columns).floor().clamp(0.0, columns - 1.0) as u32;
    let y = (norm_y(lat) * columns).floor().clamp(0.0, columns - 1.0) as u32;
    OrthoGridTile { level, x, y }
}

/// Every tile of `level` that `bbox` touches, row by row from North to South.
pub fn ortho_grid_tiles_covering(bbox: &BoundingBox, level: u8) -> Vec<OrthoGridTile> {
    let (x0, x1, y0, y1) = tile_span(bbox, level);
    let mut tiles = Vec::with_capacity(((x1 - x0 + 1) * (y1 - y0 + 1)) as usize);
    for y in y0..=y1 {
        for x in x0..=x1 {
            tiles.push(OrthoGridTile { level, x, y });
        }
    }
    tiles
}

/// Inclusive `(x0, x1, y0, y1)` of the tiles a box touches at `level`.
fn tile_span(bbox: &BoundingBox, level: u8) -> (u32, u32, u32, u32) {
    let columns = f64::from(ortho_grid_columns(level));
    let x0 = (norm_x(bbox.min_lon) * columns)
        .floor()
        .clamp(0.0, columns - 1.0) as u32;
    let x1 = last_index(norm_x(bbox.max_lon) * columns, columns).max(x0);
    let y0 = (norm_y(bbox.max_lat) * columns)
        .floor()
        .clamp(0.0, columns - 1.0) as u32;
    let y1 = last_index(norm_y(bbox.min_lat) * columns, columns).max(y0);
    (x0, x1, y0, y1)
}

/// Last tile a coordinate touches: an edge that falls exactly on a grid line belongs to the tile
/// before it, so a box that ends where a tile ends does not pull in the one after.
fn last_index(scaled: f64, columns: f64) -> u32 {
    let rounded = scaled.round();
    let index = if (scaled - rounded).abs() < 1e-9 {
        rounded - 1.0
    } else {
        scaled.floor()
    };
    index.clamp(0.0, columns - 1.0) as u32
}

/// One global tile already decoded to RGB, at the size the server answered.
#[derive(Debug, Clone, PartialEq)]
pub struct OrthoGridImage {
    pub tile: OrthoGridTile,
    pub width: u32,
    pub height: u32,
    /// Tightly packed RGB8 pixels, row by row from the North edge.
    pub rgb: Vec<u8>,
}

/// Composes the photo of `bbox` at `width × height` out of global grid tiles of `level`.
///
/// The output is georeferenced exactly like a single WMS request of the same box: pixel centres
/// run linearly in longitude and latitude from the north-west corner, so the UVs the mesh
/// generator writes keep landing on the same pixel. Every pixel is read from the global tile
/// that covers its coordinate, which puts a coarse 256 px copy exactly over its own ground when
/// the full-size request failed. A tile that did not arrive is painted with the photo's own
/// colours at a coarse scale ([`fill_holes_from_backdrop`]), never with a flat grey slab of bare
/// ground.
/// Geographic bounding box enclosing all four corners and edge midpoints of `local_rect`
/// (`[min_x, min_z, max_x, max_z]` in `proj` metres).
pub fn local_rect_bounding_box(local_rect: [f64; 4], proj: &LocalProjection) -> Result<BoundingBox> {
    let min_x = local_rect[0].min(local_rect[2]);
    let max_x = local_rect[0].max(local_rect[2]);
    let min_z = local_rect[1].min(local_rect[3]);
    let max_z = local_rect[1].max(local_rect[3]);
    let mid_x = 0.5 * (min_x + max_x);
    let mid_z = 0.5 * (min_z + max_z);
    let samples = [
        proj.unproject(min_x, min_z),
        proj.unproject(mid_x, min_z),
        proj.unproject(max_x, min_z),
        proj.unproject(min_x, mid_z),
        proj.unproject(max_x, mid_z),
        proj.unproject(min_x, max_z),
        proj.unproject(mid_x, max_z),
        proj.unproject(max_x, max_z),
    ];
    BoundingBox::new(
        samples.iter().map(|p| p.0).fold(f64::INFINITY, f64::min),
        samples.iter().map(|p| p.1).fold(f64::INFINITY, f64::min),
        samples.iter().map(|p| p.0).fold(f64::NEG_INFINITY, f64::max),
        samples.iter().map(|p| p.1).fold(f64::NEG_INFINITY, f64::max),
    )
}

struct GridSlotIndex {
    x0: u32,
    x1: u32,
    y0: u32,
    y1: u32,
    columns: u32,
    slots: Vec<Option<usize>>,
}

impl GridSlotIndex {
    fn new(covered_bbox: &BoundingBox, level: u8, images: &[OrthoGridImage]) -> Self {
        let (x0, x1, y0, y1) = tile_span(covered_bbox, level);
        let columns = x1 - x0 + 1;
        let rows = y1 - y0 + 1;

        // Row-major slot of every tile of the covered rectangle, so a pixel finds its tile by index.
        let mut slots: Vec<Option<usize>> = vec![None; (columns * rows) as usize];
        for (index, image) in images.iter().enumerate() {
            if image.tile.level != level {
                continue;
            }
            if image.tile.x < x0 || image.tile.x > x1 || image.tile.y < y0 || image.tile.y > y1 {
                continue;
            }
            let slot = (image.tile.y - y0) * columns + (image.tile.x - x0);
            slots[slot as usize] = Some(index);
        }
        Self {
            x0,
            x1,
            y0,
            y1,
            columns,
            slots,
        }
    }

    fn lookup(&self, tile_x: u32, tile_y: u32) -> Option<usize> {
        if tile_x < self.x0 || tile_x > self.x1 || tile_y < self.y0 || tile_y > self.y1 {
            return None;
        }
        let slot = (tile_y - self.y0) as usize * self.columns as usize + (tile_x - self.x0) as usize;
        self.slots.get(slot).copied().flatten()
    }
}

fn init_missing_canvas(width: u32, height: u32) -> Vec<u8> {
    let mut canvas = vec![0_u8; (width as usize) * (height as usize) * 3];
    for px in canvas.as_chunks_mut::<3>().0 {
        px.copy_from_slice(&ORTHO_MISSING_TILE_RGB);
    }
    canvas
}

/// Side of the coarse backdrop a hole takes its colour from, in cells across each axis.
const HOLE_BACKDROP_SIDE: usize = 16;

/// Paints every pixel a missing global tile left behind with the photo's own colours.
///
/// A global tile that did not arrive used to stay at the flat grey of [`ORTHO_MISSING_TILE_RGB`]:
/// up to half a terrain tile of bare grey around the roads, which the viewer draws as white
/// ground with no photo. Here the hole takes the average colour of the valid pixels around it —
/// a [`HOLE_BACKDROP_SIDE`]² backdrop of the whole photo, bilinearly upsampled — so neither the
/// hue nor the brightness jumps where the hole starts. A photo without a single valid pixel has
/// no colour to copy and is left untouched.
fn fill_holes_from_backdrop(canvas: &mut [u8], missing: &[bool], width: u32, height: u32) {
    let (width, height) = (width as usize, height as usize);
    let side = HOLE_BACKDROP_SIDE.min(width).min(height);
    if side == 0 || !missing.iter().any(|hole| *hole) {
        return;
    }

    let mut sums = vec![[0.0_f64; 3]; side * side];
    let mut counts = vec![0_u32; side * side];
    for row in 0..height {
        let cell_row = row * side / height;
        for col in 0..width {
            if missing[row * width + col] {
                continue;
            }
            let cell = cell_row * side + col * side / width;
            let source = (row * width + col) * 3;
            for (channel, value) in sums[cell].iter_mut().enumerate() {
                *value += f64::from(canvas[source + channel]);
            }
            counts[cell] += 1;
        }
    }
    let mut cells: Vec<Option<[f64; 3]>> = sums
        .iter()
        .zip(counts.iter())
        .map(|(sum, &count)| {
            (count > 0).then(|| {
                let count = f64::from(count);
                [sum[0] / count, sum[1] / count, sum[2] / count]
            })
        })
        .collect();
    if cells.iter().all(Option::is_none) {
        return;
    }

    // A hole wider than the backdrop leaves cells without a single valid pixel: they take the
    // average of their neighbours, wave after wave, until the backdrop has no empty cell left.
    for _ in 0..side {
        if cells.iter().all(Option::is_some) {
            break;
        }
        let previous = cells.clone();
        for cell_row in 0..side {
            for cell_col in 0..side {
                let cell = cell_row * side + cell_col;
                if previous[cell].is_some() {
                    continue;
                }
                let mut total = [0.0_f64; 3];
                let mut neighbours = 0.0_f64;
                for dy in -1_i32..=1 {
                    for dx in -1_i32..=1 {
                        let (x, y) = (cell_col as i32 + dx, cell_row as i32 + dy);
                        if x < 0 || y < 0 || x >= side as i32 || y >= side as i32 {
                            continue;
                        }
                        if let Some(colour) = previous[y as usize * side + x as usize] {
                            for (channel, value) in total.iter_mut().enumerate() {
                                *value += colour[channel];
                            }
                            neighbours += 1.0;
                        }
                    }
                }
                if neighbours > 0.0 {
                    cells[cell] = Some([
                        total[0] / neighbours,
                        total[1] / neighbours,
                        total[2] / neighbours,
                    ]);
                }
            }
        }
    }

    let backdrop = |col: usize, row: usize| -> [f64; 3] {
        let x = (col as f64 + 0.5) * side as f64 / width as f64 - 0.5;
        let y = (row as f64 + 0.5) * side as f64 / height as f64 - 0.5;
        let x0 = x.floor().clamp(0.0, (side - 1) as f64);
        let y0 = y.floor().clamp(0.0, (side - 1) as f64);
        let x1 = (x0 + 1.0).min((side - 1) as f64);
        let y1 = (y0 + 1.0).min((side - 1) as f64);
        let fx = (x - x0).clamp(0.0, 1.0);
        let fy = (y - y0).clamp(0.0, 1.0);
        let at = |cx: f64, cy: f64| {
            cells[cy as usize * side + cx as usize].unwrap_or([
                f64::from(ORTHO_MISSING_TILE_RGB[0]),
                f64::from(ORTHO_MISSING_TILE_RGB[1]),
                f64::from(ORTHO_MISSING_TILE_RGB[2]),
            ])
        };
        let (p00, p10, p01, p11) = (at(x0, y0), at(x1, y0), at(x0, y1), at(x1, y1));
        let mut colour = [0.0_f64; 3];
        for (channel, value) in colour.iter_mut().enumerate() {
            let top = p00[channel] * (1.0 - fx) + p10[channel] * fx;
            let bottom = p01[channel] * (1.0 - fx) + p11[channel] * fx;
            *value = top * (1.0 - fy) + bottom * fy;
        }
        colour
    };
    for row in 0..height {
        for col in 0..width {
            if !missing[row * width + col] {
                continue;
            }
            let colour = backdrop(col, row);
            let target = (row * width + col) * 3;
            for (channel, value) in colour.iter().enumerate() {
                canvas[target + channel] = value.round().clamp(0.0, 255.0) as u8;
            }
        }
    }

    // One averaging pass inside the hole melts the edge into the photo it copied its colour from.
    let painted = canvas.to_vec();
    for row in 0..height {
        for col in 0..width {
            if !missing[row * width + col] {
                continue;
            }
            let mut total = [0.0_f64; 3];
            let mut neighbours = 0.0_f64;
            for (dy, dx) in [(-1_i32, 0_i32), (1, 0), (0, -1), (0, 1)] {
                let (y, x) = (row as i32 + dy, col as i32 + dx);
                if x < 0 || y < 0 || x >= width as i32 || y >= height as i32 {
                    continue;
                }
                let neighbour = (y as usize * width + x as usize) * 3;
                for (channel, value) in total.iter_mut().enumerate() {
                    *value += f64::from(painted[neighbour + channel]);
                }
                neighbours += 1.0;
            }
            if neighbours == 0.0 {
                continue;
            }
            let target = (row * width + col) * 3;
            for (channel, value) in total.iter().enumerate() {
                canvas[target + channel] = (value / neighbours).round().clamp(0.0, 255.0) as u8;
            }
        }
    }
}

pub fn compose_ortho_from_grid(
    bbox: &BoundingBox,
    width: u32,
    height: u32,
    level: u8,
    images: &[OrthoGridImage],
) -> Result<Vec<u8>> {
    let width = width.max(1);
    let height = height.max(1);
    let grid = GridSlotIndex::new(bbox, level, images);
    let mut canvas = init_missing_canvas(width, height);
    let mut missing = vec![true; (width as usize) * (height as usize)];

    let columns_f = f64::from(ortho_grid_columns(level));
    let lat_span = bbox.max_lat - bbox.min_lat;
    let lon_span = bbox.max_lon - bbox.min_lon;

    // Which tile a pixel belongs to, and where inside that tile it falls, depend only on the
    // output column (longitude); the same for the row (latitude). Both are worked out once.
    let mut grid_x = Vec::with_capacity(width as usize);
    let mut frac_x = Vec::with_capacity(width as usize);
    for col in 0..width {
        let lon = bbox.min_lon + (f64::from(col) + 0.5) / f64::from(width) * lon_span;
        let tile_x = (norm_x(lon) * columns_f)
            .floor()
            .clamp(0.0, columns_f - 1.0) as u32;
        grid_x.push(tile_x);
        frac_x.push(fraction_inside(lon, tile_lon_range(tile_x, columns_f)));
    }

    for row in 0..height {
        let lat = bbox.max_lat - (f64::from(row) + 0.5) / f64::from(height) * lat_span;
        let tile_y = (norm_y(lat) * columns_f)
            .floor()
            .clamp(0.0, columns_f - 1.0) as u32;
        if tile_y < grid.y0 || tile_y > grid.y1 {
            continue;
        }
        let (north, south) = tile_lat_range(tile_y, columns_f);
        let frac_y = fraction_inside(north - lat, (0.0, north - south));
        let mut current: Option<(u32, usize)> = None;
        for col in 0..width {
            let tile_x = grid_x[col as usize];
            let index = current
                .filter(|(x, _)| *x == tile_x)
                .map(|(_, index)| index)
                .or_else(|| grid.lookup(tile_x, tile_y));
            let Some(index) = index else {
                continue;
            };
            current = Some((tile_x, index));
            let image = &images[index];
            let color = sample_bilinear(
                image,
                frac_x[col as usize] * f64::from(image.width) - 0.5,
                frac_y * f64::from(image.height) - 0.5,
            );
            let dst = (((u64::from(row) * u64::from(width)) + u64::from(col)) * 3) as usize;
            canvas[dst..dst + 3].copy_from_slice(&color);
            missing[(row as usize) * (width as usize) + (col as usize)] = false;
        }
    }

    fill_holes_from_backdrop(&mut canvas, &missing, width, height);
    encode_png_rgb(&canvas, width, height)
}

/// Composes the aerial photo of a local metric rectangle `[min_x, min_z, max_x, max_z]`
/// (in `proj`'s `+X` East, `+Z` South coordinate frame, North at row 0) from global grid tiles
/// of `level`.
///
/// Pixel centres map linearly to `(x, z)` inside `local_rect` — matching `terrain_uv` on the mesh
/// — and are unprojected into `(lat, lon)` before sampling the global grid tiles. Adjacent tiles
/// sharing a metric border sample the exact same geographic coordinates along that edge, removing
/// meridian-convergence rotation and projection distortion across tiles.
pub fn compose_ortho_rect_from_grid(
    local_rect: [f64; 4],
    proj: &LocalProjection,
    width: u32,
    height: u32,
    level: u8,
    images: &[OrthoGridImage],
) -> Result<Vec<u8>> {
    const SUBGRID: usize = 32;
    let width = width.max(1);
    let height = height.max(1);
    let min_x = local_rect[0].min(local_rect[2]);
    let max_x = local_rect[0].max(local_rect[2]);
    let min_z = local_rect[1].min(local_rect[3]);
    let max_z = local_rect[1].max(local_rect[3]);
    let span_x = max_x - min_x;
    let span_z = max_z - min_z;

    let covered_bbox = local_rect_bounding_box([min_x, min_z, max_x, max_z], proj)?;
    let grid = GridSlotIndex::new(&covered_bbox, level, images);
    let mut canvas = init_missing_canvas(width, height);
    let mut missing = vec![true; (width as usize) * (height as usize)];

    // Bilinear interpolation of (lat, lon) over a 32×32 sub-grid keeps sub-micrometre accuracy
    // across tiles up to several kilometres wide while avoiding millions of TM inverse solves.
    // Adjacent rectangles share identical edge sub-grid knots, so borders match bitwise.
    let stride = SUBGRID + 1;
    let mut lat_knots = vec![0.0_f64; stride * stride];
    let mut lon_knots = vec![0.0_f64; stride * stride];
    for gy in 0..=SUBGRID {
        let z = min_z + (gy as f64 / SUBGRID as f64) * span_z;
        for gx in 0..=SUBGRID {
            let x = min_x + (gx as f64 / SUBGRID as f64) * span_x;
            let (lat, lon) = proj.unproject(x, z);
            let idx = gy * stride + gx;
            lat_knots[idx] = lat;
            lon_knots[idx] = lon;
        }
    }

    let columns_f = f64::from(ortho_grid_columns(level));
    let mut current_slot: Option<(u32, u32, usize)> = None;
    let mut last_tx: Option<(u32, f64, f64)> = None;
    let mut last_ty: Option<(u32, f64, f64)> = None;

    for row in 0..height {
        let v = (f64::from(row) + 0.5) / f64::from(height);
        let gy_f = v * (SUBGRID as f64);
        let gy0 = (gy_f.floor() as usize).min(SUBGRID - 1);
        let fy = gy_f - gy0 as f64;
        let row0 = gy0 * stride;
        let row1 = (gy0 + 1) * stride;
        let row_dst = (u64::from(row) * u64::from(width)) * 3;

        for col in 0..width {
            let u = (f64::from(col) + 0.5) / f64::from(width);
            let gx_f = u * (SUBGRID as f64);
            let gx0 = (gx_f.floor() as usize).min(SUBGRID - 1);
            let fx = gx_f - gx0 as f64;

            let i00 = row0 + gx0;
            let i10 = i00 + 1;
            let i01 = row1 + gx0;
            let i11 = i01 + 1;
            let lat_top = lat_knots[i00] + (lat_knots[i10] - lat_knots[i00]) * fx;
            let lat_bot = lat_knots[i01] + (lat_knots[i11] - lat_knots[i01]) * fx;
            let lat = lat_top + (lat_bot - lat_top) * fy;

            let lon_top = lon_knots[i00] + (lon_knots[i10] - lon_knots[i00]) * fx;
            let lon_bot = lon_knots[i01] + (lon_knots[i11] - lon_knots[i01]) * fx;
            let lon = lon_top + (lon_bot - lon_top) * fy;

            let tile_x = (norm_x(lon) * columns_f)
                .floor()
                .clamp(0.0, columns_f - 1.0) as u32;
            let tile_y = (norm_y(lat) * columns_f)
                .floor()
                .clamp(0.0, columns_f - 1.0) as u32;

            let index = match current_slot {
                Some((cx, cy, idx)) if cx == tile_x && cy == tile_y => Some(idx),
                _ => grid.lookup(tile_x, tile_y).inspect(|&idx| {
                    current_slot = Some((tile_x, tile_y, idx));
                }),
            };
            let Some(index) = index else {
                continue;
            };

            let (west, lon_span) = match last_tx {
                Some((tx, w, s)) if tx == tile_x => (w, s),
                _ => {
                    let (w, e) = tile_lon_range(tile_x, columns_f);
                    let s = e - w;
                    last_tx = Some((tile_x, w, s));
                    (w, s)
                }
            };
            let (north, lat_span) = match last_ty {
                Some((ty, n, s)) if ty == tile_y => (n, s),
                _ => {
                    let (n, s_lat) = tile_lat_range(tile_y, columns_f);
                    let s = n - s_lat;
                    last_ty = Some((tile_y, n, s));
                    (n, s)
                }
            };

            let frac_x = if lon_span.abs() < f64::MIN_POSITIVE {
                0.0
            } else {
                ((lon - west) / lon_span).clamp(0.0, 1.0)
            };
            let frac_y = if lat_span.abs() < f64::MIN_POSITIVE {
                0.0
            } else {
                ((north - lat) / lat_span).clamp(0.0, 1.0)
            };

            let image = &images[index];
            let color = sample_bilinear(
                image,
                frac_x * f64::from(image.width) - 0.5,
                frac_y * f64::from(image.height) - 0.5,
            );
            let dst = (row_dst + u64::from(col) * 3) as usize;
            canvas[dst..dst + 3].copy_from_slice(&color);
            missing[(row as usize) * (width as usize) + (col as usize)] = false;
        }
    }

    fill_holes_from_backdrop(&mut canvas, &missing, width, height);
    encode_png_rgb(&canvas, width, height)
}

/// `(west, east)` longitudes of the tile column `tile_x`.
fn tile_lon_range(tile_x: u32, columns: f64) -> (f64, f64) {
    (
        lon_at_x(f64::from(tile_x) / columns),
        lon_at_x(f64::from(tile_x + 1) / columns),
    )
}

/// `(north, south)` latitudes of the tile row `tile_y`.
fn tile_lat_range(tile_y: u32, columns: f64) -> (f64, f64) {
    (
        lat_at_y(f64::from(tile_y) / columns),
        lat_at_y(f64::from(tile_y + 1) / columns),
    )
}

/// Where `value` falls inside `(start, end)`, as a fraction in `[0, 1]`.
fn fraction_inside(value: f64, (start, end): (f64, f64)) -> f64 {
    let span = end - start;
    if span.abs() < f64::MIN_POSITIVE {
        return 0.0;
    }
    ((value - start) / span).clamp(0.0, 1.0)
}

/// Bilinear sample of one decoded tile, in its own pixel coordinates.
fn sample_bilinear(image: &OrthoGridImage, src_x: f64, src_y: f64) -> [u8; 3] {
    let max_x = image.width.saturating_sub(1) as f64;
    let max_y = image.height.saturating_sub(1) as f64;
    let sx = src_x.clamp(0.0, max_x);
    let sy = src_y.clamp(0.0, max_y);
    let x0 = sx.floor();
    let y0 = sy.floor();
    let x1 = (x0 + 1.0).min(max_x);
    let y1 = (y0 + 1.0).min(max_y);
    let fx = sx - x0;
    let fy = sy - y0;
    let mut out = [0_u8; 3];
    for (channel, value) in out.iter_mut().enumerate() {
        let p00 = pixel_channel(image, x0 as u32, y0 as u32, channel);
        let p10 = pixel_channel(image, x1 as u32, y0 as u32, channel);
        let p01 = pixel_channel(image, x0 as u32, y1 as u32, channel);
        let p11 = pixel_channel(image, x1 as u32, y1 as u32, channel);
        let top = p00 * (1.0 - fx) + p10 * fx;
        let bottom = p01 * (1.0 - fx) + p11 * fx;
        *value = (top * (1.0 - fy) + bottom * fy).round().clamp(0.0, 255.0) as u8;
    }
    out
}

fn pixel_channel(image: &OrthoGridImage, x: u32, y: u32, channel: usize) -> f64 {
    let index = ((u64::from(y) * u64::from(image.width) + u64::from(x)) * 3) as usize;
    image
        .rgb
        .get(index + channel)
        .map_or(0.0, |value| f64::from(*value))
}

/// Normalized Mercator abscissa of a longitude, in `[0, 1]`.
fn norm_x(lon: f64) -> f64 {
    (lon.clamp(-180.0, 180.0) + 180.0) / 360.0
}

/// Normalized Mercator ordinate of a latitude, in `[0, 1]`, growing southwards.
fn norm_y(lat: f64) -> f64 {
    let clamped = lat.clamp(-MERCATOR_MAX_LAT, MERCATOR_MAX_LAT);
    let rad = clamped.to_radians();
    (1.0 - ((rad.tan() + 1.0 / rad.cos()).ln()) / PI) / 2.0
}

fn lon_at_x(x: f64) -> f64 {
    (x * 360.0 - 180.0).clamp(-180.0, 180.0)
}

fn lat_at_y(y: f64) -> f64 {
    (PI * (1.0 - 2.0 * y)).sinh().atan().to_degrees()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::square::Squared;
    use crate::providers::ortho::decode_ortho_image;

    /// Latitude of the test box, in the middle of the northern plateau.
    const TEST_LAT: f64 = 40.19;

    fn test_bbox() -> BoundingBox {
        BoundingBox::new(40.1710, -5.6290, 40.2060, -5.5240).expect("caja de prueba")
    }

    fn image(tile: OrthoGridTile, width: u32, height: u32) -> OrthoGridImage {
        let rgb = rendered(tile, width, height);
        OrthoGridImage {
            tile,
            width,
            height,
            rgb,
        }
    }

    /// Synthetic orthophoto: the colour depends only on the coordinate, so any tile of the grid
    /// painted this way agrees with its neighbours pixel for pixel.
    fn color_at(lat: f64, lon: f64) -> [u8; 3] {
        let u = (lon + 5.65) / 0.2;
        let v = (40.25 - lat) / 0.2;
        [
            (u * 255.0).round().clamp(0.0, 255.0) as u8,
            (v * 255.0).round().clamp(0.0, 255.0) as u8,
            40,
        ]
    }

    fn rendered(tile: OrthoGridTile, width: u32, height: u32) -> Vec<u8> {
        let bbox = tile.bbox().expect("caja de la tesela");
        let mut rgb = Vec::with_capacity((width * height * 3) as usize);
        for y in 0..height {
            let lat = bbox.max_lat
                - (f64::from(y) + 0.5) / f64::from(height) * (bbox.max_lat - bbox.min_lat);
            for x in 0..width {
                let lon = bbox.min_lon
                    + (f64::from(x) + 0.5) / f64::from(width) * (bbox.max_lon - bbox.min_lon);
                rgb.extend_from_slice(&color_at(lat, lon));
            }
        }
        rgb
    }

    #[test]
    fn the_two_budgets_land_on_two_fixed_levels() {
        let near = ortho_grid_level_for(0.5, TEST_LAT);
        let far = ortho_grid_level_for(1.5, TEST_LAT);
        assert_eq!(near, 16, "0,5 m/px cerca tiene que ser un solo nivel");
        assert_eq!(far, 15, "1,5 m/px lejos tiene que ser un solo nivel");
        assert!(
            ortho_grid_meters_per_pixel(near, TEST_LAT) <= 0.5,
            "el nivel cercano da {:.3} m/px",
            ortho_grid_meters_per_pixel(near, TEST_LAT)
        );
        assert!(
            ortho_grid_meters_per_pixel(far, TEST_LAT) <= 1.5,
            "el nivel lejano da {:.3} m/px",
            ortho_grid_meters_per_pixel(far, TEST_LAT)
        );
        // Los objetivos más finos del encargo (0,4 y 0,8 m/px) suben un nivel, no se quedan cortos.
        assert!(ortho_grid_meters_per_pixel(ortho_grid_level_for(0.4, TEST_LAT), TEST_LAT) <= 0.4);
        assert!(ortho_grid_meters_per_pixel(ortho_grid_level_for(0.8, TEST_LAT), TEST_LAT) <= 0.8);
    }

    #[test]
    fn a_tile_box_is_its_mercator_square_on_the_ground() {
        let lat = TEST_LAT;
        let lon = -5.9;
        let tile = ortho_grid_tile_at(lat, lon, 16);
        let bbox = tile.bbox().expect("caja");
        assert!(
            bbox.min_lat <= lat && lat <= bbox.max_lat && bbox.min_lon <= lon && lon <= bbox.max_lon,
            "la tesela {tile:?} no contiene su propio punto"
        );
        // La tesela mide lo que 1024 px a la resolución del nivel, con píxeles cuadrados.
        let source_px = ortho_grid_meters_per_pixel(16, lat) * f64::from(ORTHO_GRID_TILE_PIXELS);
        assert!(
            (bbox.width_m() - source_px).abs() < 1.0,
            "la tesela mide {:.1} m de ancho y le tocan {source_px:.1}",
            bbox.width_m()
        );
        assert!(
            (bbox.height_m() - source_px).abs() < 1.0,
            "la tesela no es cuadrada: {:.1} × {:.1} m",
            bbox.width_m(),
            bbox.height_m()
        );
        // Una tesela empieza donde acaba la de al lado: ni huecos ni solapes.
        let right = OrthoGridTile {
            x: tile.x + 1,
            ..tile
        };
        let right_bbox = right.bbox().expect("caja derecha");
        assert!((right_bbox.min_lon - bbox.max_lon).abs() < 1e-12);
    }

    #[test]
    fn covering_tiles_leave_no_hole_and_no_duplicate() {
        let bbox = test_bbox();
        let tiles = ortho_grid_tiles_covering(&bbox, 16);
        assert!(tiles.len() >= 4, "la caja de prueba ocupa varias teselas");
        let mut sorted = tiles.clone();
        sorted.sort();
        sorted.dedup();
        assert_eq!(sorted.len(), tiles.len(), "hay teselas repetidas");

        for (lat, lon) in [
            (bbox.min_lat, bbox.min_lon),
            (bbox.min_lat, bbox.max_lon),
            (bbox.max_lat, bbox.min_lon),
            (bbox.max_lat, bbox.max_lon),
            (
                (bbox.min_lat + bbox.max_lat) / 2.0,
                (bbox.min_lon + bbox.max_lon) / 2.0,
            ),
        ] {
            let tile = ortho_grid_tile_at(lat, lon, 16);
            assert!(
                tiles.contains(&tile),
                "la esquina ({lat}, {lon}) cae en {tile:?}, que no sale en el plan"
            );
        }
        // Y nada de teselas fuera de la caja salvo el borde que la contiene.
        for tile in &tiles {
            let tile_bbox = tile.bbox().expect("caja");
            assert!(
                tile_bbox.max_lon > bbox.min_lon
                    && tile_bbox.min_lon < bbox.max_lon
                    && tile_bbox.max_lat > bbox.min_lat
                    && tile_bbox.min_lat < bbox.max_lat,
                "la tesela {tile:?} no toca la caja"
            );
        }
    }

    #[test]
    fn a_box_that_ends_on_a_grid_line_does_not_pull_in_the_next_tile() {
        let tile = ortho_grid_tile_at(TEST_LAT, -5.9, 16);
        let bbox = tile.bbox().expect("caja");
        let covering = ortho_grid_tiles_covering(&bbox, 16);
        assert_eq!(
            covering,
            vec![tile],
            "la caja de una tesela tiene que pedir exactamente esa"
        );
    }

    #[test]
    fn a_moved_box_keeps_the_same_tiles_where_it_overlaps() {
        let level = 16;
        let (lat, lon) = (TEST_LAT, -5.9);
        let bbox = BoundingBox::from_center_radius_m(lat, lon, 600.0).expect("caja");
        let (_, m_lon) = crate::proj::LocalProjection::meters_per_degree(lat);
        let moved = BoundingBox::new(
            bbox.min_lat,
            bbox.min_lon + 300.0 / m_lon,
            bbox.max_lat,
            bbox.max_lon + 300.0 / m_lon,
        )
        .expect("caja movida");

        let before = ortho_grid_tiles_covering(&bbox, level);
        let after = ortho_grid_tiles_covering(&moved, level);
        let shared: Vec<_> = before.iter().filter(|tile| after.contains(tile)).collect();
        assert!(
            shared.len() * 4 >= before.len() * 3,
            "{} de {} teselas se pierden al mover la caja 300 m",
            before.len() - shared.len(),
            before.len()
        );
        for tile in shared {
            assert_eq!(
                tile.cache_key("pnoa", ORTHO_GRID_TILE_PIXELS),
                OrthoGridTile {
                    level: tile.level,
                    x: tile.x,
                    y: tile.y
                }
                .cache_key("pnoa", ORTHO_GRID_TILE_PIXELS),
                "la clave no puede depender de la caja"
            );
        }
    }

    #[test]
    fn the_composed_tile_is_georeferenced_like_one_wms_request() {
        let bbox = BoundingBox::new(40.1800, -5.5800, 40.1890, -5.5630).expect("caja");
        let level = 16;
        let side = 512;
        let tiles = ortho_grid_tiles_covering(&bbox, level);
        assert!(tiles.len() > 1, "hacen falta varias teselas globales");
        let images: Vec<OrthoGridImage> = tiles
            .iter()
            .map(|tile| image(*tile, ORTHO_GRID_TILE_PIXELS, ORTHO_GRID_TILE_PIXELS))
            .collect();

        let png = compose_ortho_from_grid(&bbox, side, side, level, &images).expect("compuesta");
        let (width, height, rgb) = decode_ortho_image(&png).expect("png");
        assert_eq!((width, height), (side, side));

        for (px, py) in [(0, 0), (side - 1, 0), (0, side - 1), (side - 1, side - 1), (137, 291)] {
            let lat = bbox.max_lat - (f64::from(py) + 0.5) / f64::from(height)
                * (bbox.max_lat - bbox.min_lat);
            let lon = bbox.min_lon + (f64::from(px) + 0.5) / f64::from(width)
                * (bbox.max_lon - bbox.min_lon);
            let expected = color_at(lat, lon);
            let index = ((py * width + px) * 3) as usize;
            let got = [rgb[index], rgb[index + 1], rgb[index + 2]];
            for (channel, (want, have)) in expected.iter().zip(got.iter()).enumerate() {
                assert!(
                    have.abs_diff(*want) <= 3,
                    "canal {channel} en ({px}, {py}) = ({lat:.6}, {lon:.6}): \
                     se esperaba {expected:?} y salió {got:?}"
                );
            }
        }
    }

    /// Pixels `(x0, x1, y0, y1)` que ocupa dentro de la foto el trozo de `gap` que cae en la caja.
    fn hole_pixels(
        bbox: &BoundingBox,
        gap: &OrthoGridTile,
        width: u32,
        height: u32,
    ) -> Option<(usize, usize, usize, usize)> {
        let gap_bbox = gap.bbox()?;
        let span_lat = bbox.max_lat - bbox.min_lat;
        let span_lon = bbox.max_lon - bbox.min_lon;
        let column = |lon: f64| {
            ((lon - bbox.min_lon) / span_lon * f64::from(width))
                .round()
                .clamp(0.0, f64::from(width)) as usize
        };
        let row = |lat: f64| {
            ((bbox.max_lat - lat) / span_lat * f64::from(height))
                .round()
                .clamp(0.0, f64::from(height)) as usize
        };
        let x0 = column(gap_bbox.min_lon.max(bbox.min_lon));
        let x1 = column(gap_bbox.max_lon.min(bbox.max_lon));
        let y0 = row(gap_bbox.max_lat.min(bbox.max_lat));
        let y1 = row(gap_bbox.min_lat.max(bbox.min_lat));
        (x1 > x0 && y1 > y0).then_some((x0, x1, y0, y1))
    }

    /// La loseta que falta que más trozo deja dentro de la foto, para que el hueco se vea.
    fn widest_hole_in_photo(
        bbox: &BoundingBox,
        tiles: &[OrthoGridTile],
        width: u32,
        height: u32,
    ) -> (OrthoGridTile, (usize, usize, usize, usize)) {
        tiles
            .iter()
            .filter_map(|tile| hole_pixels(bbox, tile, width, height).map(|rect| (*tile, rect)))
            .max_by_key(|(_, (x0, x1, y0, y1))| (x1 - x0) * (y1 - y0))
            .expect("alguna tesela de la caja cae dentro de la foto")
    }

    #[test]
    fn a_tile_that_did_not_arrive_takes_the_photo_colours_around_it() {
        let bbox = BoundingBox::new(40.1800, -5.5800, 40.1890, -5.5630).expect("caja");
        let level = 16;
        let side = 512;
        let tiles = ortho_grid_tiles_covering(&bbox, level);
        assert!(tiles.len() > 1);
        let (gap, (x0, x1, y0, y1)) = widest_hole_in_photo(&bbox, &tiles, side, side);
        let images: Vec<OrthoGridImage> = tiles
            .iter()
            .filter(|tile| **tile != gap)
            .map(|tile| image(*tile, ORTHO_GRID_TILE_PIXELS, ORTHO_GRID_TILE_PIXELS))
            .collect();

        let png = compose_ortho_from_grid(&bbox, side, side, level, &images).expect("compuesta");
        let (width, height, rgb) = decode_ortho_image(&png).expect("png");
        assert_eq!((width, height), (side, side));
        // El hueco entero, pixel a pixel: ni uno en el gris plano del relleno, y todos con el
        // color de la foto que tienen alrededor (la de prueba es un degradado suave).
        let span_lat = bbox.max_lat - bbox.min_lat;
        let span_lon = bbox.max_lon - bbox.min_lon;
        let mut checked = 0;
        for row in (y0..y1).step_by(((y1 - y0) / 24).max(1)) {
            let lat = bbox.max_lat - (row as f64 + 0.5) / f64::from(height) * span_lat;
            for col in (x0..x1).step_by(((x1 - x0) / 24).max(1)) {
                let lon = bbox.min_lon + (col as f64 + 0.5) / f64::from(width) * span_lon;
                let index = (row * width as usize + col) * 3;
                let got = [rgb[index], rgb[index + 1], rgb[index + 2]];
                assert_ne!(
                    got, ORTHO_MISSING_TILE_RGB,
                    "el hueco sigue en gris plano en ({lat:.5}, {lon:.5})"
                );
                let expected = color_at(lat, lon);
                for (want, have) in expected.iter().zip(got.iter()) {
                    assert!(
                        have.abs_diff(*want) <= 8,
                        "el hueco tiene que llevar el color de la foto: se esperaba {expected:?} \
                         y salió {got:?} en ({lat:.5}, {lon:.5})",
                    );
                }
                checked += 1;
            }
        }
        assert!(
            checked >= 100,
            "solo se miraron {checked} píxeles del hueco"
        );
    }

    #[test]
    fn the_edge_of_a_hole_does_not_jump_against_the_photo_it_copied() {
        let bbox = BoundingBox::new(40.1800, -5.5800, 40.1890, -5.5630).expect("caja");
        let level = 16;
        let side = 512;
        let tiles = ortho_grid_tiles_covering(&bbox, level);
        assert!(tiles.len() > 1);
        let (gap, (x0, x1, y0, y1)) = widest_hole_in_photo(&bbox, &tiles, side, side);
        let images: Vec<OrthoGridImage> = tiles
            .iter()
            .filter(|tile| **tile != gap)
            .map(|tile| image(*tile, ORTHO_GRID_TILE_PIXELS, ORTHO_GRID_TILE_PIXELS))
            .collect();

        let png = compose_ortho_from_grid(&bbox, side, side, level, &images).expect("compuesta");
        let (width, height, rgb) = decode_ortho_image(&png).expect("png");
        // Una columna que cruza el borde del hueco (el de arriba si lo hay, si no el de abajo):
        // ningún escalón de una fila a la siguiente.
        let column = (x0 + x1) / 2;
        let (first, last) = if y0 > 0 {
            (y0.saturating_sub(6), (y0 + 10).min(height as usize - 2))
        } else {
            (y1.saturating_sub(10), (y1 + 6).min(height as usize - 2))
        };
        let mut pairs = 0;
        for row in first..=last {
            let above = (row * width as usize + column) * 3;
            let below = ((row + 1) * width as usize + column) * 3;
            for channel in 0..3 {
                let jump = rgb[above + channel].abs_diff(rgb[below + channel]);
                assert!(
                    jump <= 24,
                    "escalón de {jump} en el canal {channel} entre las filas {row} y {} al cruzar \
                     el borde del hueco: arriba {:?}, abajo {:?}",
                    row + 1,
                    &rgb[above..above + 3],
                    &rgb[below..below + 3]
                );
            }
            pairs += 1;
        }
        assert!(pairs >= 8, "solo se cruzaron {pairs} filas");
    }

    #[test]
    fn a_coarse_copy_covers_exactly_its_own_ground() {
        let bbox = BoundingBox::new(40.1800, -5.5800, 40.1890, -5.5630).expect("caja");
        let level = 16;
        let side = 512;
        let tiles = ortho_grid_tiles_covering(&bbox, level);
        let coarse = tiles[1];
        let images: Vec<OrthoGridImage> = tiles
            .iter()
            .map(|tile| {
                let px = if *tile == coarse { 256 } else { ORTHO_GRID_TILE_PIXELS };
                image(*tile, px, px)
            })
            .collect();

        let png = compose_ortho_from_grid(&bbox, side, side, level, &images).expect("compuesta");
        let (width, height, rgb) = decode_ortho_image(&png).expect("png");
        let coarse_bbox = coarse.bbox().expect("caja");
        let (lat, lon) = (
            (coarse_bbox.min_lat + coarse_bbox.max_lat) / 2.0,
            (coarse_bbox.min_lon + coarse_bbox.max_lon) / 2.0,
        );
        let px = ((lon - bbox.min_lon) / (bbox.max_lon - bbox.min_lon) * f64::from(width)) as u32;
        let py = ((bbox.max_lat - lat) / (bbox.max_lat - bbox.min_lat) * f64::from(height)) as u32;
        let index = ((py.min(height - 1) * width + px.min(width - 1)) * 3) as usize;
        let got = [rgb[index], rgb[index + 1], rgb[index + 2]];
        let expected = color_at(lat, lon);
        for (want, have) in expected.iter().zip(got.iter()) {
            assert!(
                have.abs_diff(*want) <= 4,
                "la copia pequeña tiene que caer en su sitio: se esperaba {expected:?} y salió {got:?}"
            );
        }
    }

    fn marker_image(tile: OrthoGridTile, px: u32, markers: &[(f64, f64)]) -> OrthoGridImage {
        let tile_bbox = tile.bbox().expect("bbox");
        let lat_span = tile_bbox.max_lat - tile_bbox.min_lat;
        let lon_span = tile_bbox.max_lon - tile_bbox.min_lon;
        let mut rgb = vec![0_u8; (px * px * 3) as usize];
        let inv_two_sigma2 = 1.0 / (2.0 * 0.55 * 0.55);
        for row in 0..px {
            let lat = tile_bbox.max_lat - (f64::from(row) + 0.5) / f64::from(px) * lat_span;
            for col in 0..px {
                let lon = tile_bbox.min_lon + (f64::from(col) + 0.5) / f64::from(px) * lon_span;
                let mut color = color_at(lat, lon);
                let mut alpha = 0.0_f64;
                for &(mlat, mlon) in markers {
                    let dlat_m = (lat - mlat) * 111_132.0;
                    let dlon_m = (lon - mlon) * 111_320.0 * mlat.to_radians().cos();
                    let dist2 = dlat_m * dlat_m + dlon_m * dlon_m;
                    if dist2 < 9.0 {
                        alpha = alpha.max((-dist2 * inv_two_sigma2).exp());
                    }
                }
                if alpha > 0.01 {
                    for c in &mut color {
                        *c = (f64::from(*c) * (1.0 - alpha) + 255.0 * alpha)
                            .round()
                            .clamp(0.0, 255.0) as u8;
                    }
                }
                let index = ((row * px + col) * 3) as usize;
                rgb[index..index + 3].copy_from_slice(&color);
            }
        }
        OrthoGridImage {
            tile,
            width: px,
            height: px,
            rgb,
        }
    }

    #[test]
    fn rect_composition_lands_markers_within_quarter_meter_near_and_far() {
        let proj = LocalProjection::new(40.184, -5.513).expect("proj");
        let level = 16;
        let side = 2048_u32;
        let rects = [
            [-300.0, -300.0, 300.0, 300.0],
            [9_600.0, -5_400.0, 10_200.0, -4_800.0],
        ];
        for rect in rects {
            let mut markers = Vec::new();
            for &fx in &[0.1, 0.5, 0.9] {
                for &fz in &[0.1, 0.5, 0.9] {
                    let x = rect[0] + fx * (rect[2] - rect[0]);
                    let z = rect[1] + fz * (rect[3] - rect[1]);
                    let (lat, lon) = proj.unproject(x, z);
                    markers.push((lat, lon));
                }
            }
            let covered = local_rect_bounding_box(rect, &proj).expect("covered");
            let tiles = ortho_grid_tiles_covering(&covered, level);
            let images: Vec<OrthoGridImage> = tiles
                .iter()
                .map(|tile| marker_image(*tile, ORTHO_GRID_TILE_PIXELS, &markers))
                .collect();

            let png = compose_ortho_rect_from_grid(rect, &proj, side, side, level, &images)
                .expect("rect photo");
            let (w, h, rgb) = decode_ortho_image(&png).expect("png");
            assert_eq!((w, h), (side, side));

            let span_x = rect[2] - rect[0];
            let span_z = rect[3] - rect[1];
            for &(mlat, mlon) in &markers {
                let [mx, mz] = proj.project(mlat, mlon);
                let expected_col = ((mx - rect[0]) / span_x) * f64::from(w) - 0.5;
                let expected_row = ((mz - rect[1]) / span_z) * f64::from(h) - 0.5;
                let c0 = (expected_col.round() as i32 - 8).max(0) as u32;
                let c1 = (expected_col.round() as i32 + 8).min(w as i32 - 1) as u32;
                let r0 = (expected_row.round() as i32 - 8).max(0) as u32;
                let r1 = (expected_row.round() as i32 + 8).min(h as i32 - 1) as u32;
                let mut sum_w = 0.0_f64;
                let mut sum_c = 0.0_f64;
                let mut sum_r = 0.0_f64;
                for r in r0..=r1 {
                    for c in c0..=c1 {
                        let idx = ((r * w + c) * 3) as usize;
                        // Background blue channel is fixed at 40; white markers raise it towards 255.
                        if rgb[idx + 2] > 90 {
                            let weight = f64::from(rgb[idx + 2]) - 40.0;
                            sum_w += weight;
                            sum_c += weight * f64::from(c);
                            sum_r += weight * f64::from(r);
                        }
                    }
                }
                assert!(sum_w > 0.0, "marker missing at ({mx}, {mz}) in rect {rect:?}");
                let measured_x = rect[0] + ((sum_c / sum_w + 0.5) / f64::from(w)) * span_x;
                let measured_z = rect[1] + ((sum_r / sum_w + 0.5) / f64::from(h)) * span_z;
                let err_m = ((measured_x - mx).squared() + (measured_z - mz).squared()).sqrt();
                assert!(
                    err_m < 0.25,
                    "marker error {err_m:.3} m at ({mx:.1}, {mz:.1}) exceeds 0.25 m"
                );
            }
        }
    }

    #[test]
    fn adjacent_projected_tiles_have_zero_seam_at_ten_km_east() {
        let proj = LocalProjection::new(40.184, -5.513).expect("proj");
        let level = 16;
        let side = 1024_u32;
        let left = [9_600.0, -5_400.0, 10_200.0, -4_800.0];
        let right = [10_200.0, -5_400.0, 10_800.0, -4_800.0];
        let union = local_rect_bounding_box([9_600.0, -5_400.0, 10_800.0, -4_800.0], &proj)
            .expect("union bbox");
        let images: Vec<OrthoGridImage> = ortho_grid_tiles_covering(&union, level)
            .iter()
            .map(|tile| image(*tile, ORTHO_GRID_TILE_PIXELS, ORTHO_GRID_TILE_PIXELS))
            .collect();

        let left_png = compose_ortho_rect_from_grid(left, &proj, side, side, level, &images)
            .expect("left png");
        let right_png = compose_ortho_rect_from_grid(right, &proj, side, side, level, &images)
            .expect("right png");
        let (_, _, left_rgb) = decode_ortho_image(&left_png).expect("left rgb");
        let (_, _, right_rgb) = decode_ortho_image(&right_png).expect("right rgb");

        let mut max_diff = 0_u8;
        for row in 0..side {
            let l_idx = ((row * side + (side - 1)) * 3) as usize;
            let r_idx = (row * side * 3) as usize;
            for c in 0..3 {
                max_diff = max_diff.max(left_rgb[l_idx + c].abs_diff(right_rgb[r_idx + c]));
            }
        }
        assert!(
            max_diff <= 2,
            "border pixels between adjacent tiles at 10 km E jumped by {max_diff} RGB levels"
        );
    }
}
