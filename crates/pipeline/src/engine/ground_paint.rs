// SPDX-License-Identifier: AGPL-3.0-or-later

//! Paints the ground of a stage no aerial photo covers.
//!
//! Where the orthophoto service has no coverage the corridor keeps the flat grass texture of
//! `mat_grass` over the whole tile: at the 300 m quarter a cell next to the route is cut into,
//! 256 px of texture are 59 cm per texel, four times coarser than the 15 cm the photo band gives
//! a stage inside the covered regions. This module paints one texture per tile instead, from the
//! data the build already holds, the OSM land cover and the relief grid with the slope that comes
//! with it, at the side the photo of that tile would have had. The ground near the road ends up
//! as fine as the one a photo draws, and the look still varies from field to field instead of
//! repeating one tile.
//!
//! Nothing here invents data: a tile with no land-cover polygon is painted as the generic meadow
//! of the corridor, and every tile keeps the tone of its own class where the map knows it.

use std::collections::HashMap;

use terracorsa_ac_formats::TerrainTileTexture;
use terracorsa_core_geo::types::{ElevationGrid, LandCoverKind, LandCoverZone};

use super::TerrainTilePlan;

/// Ground colour of a tile the map gives no land cover for: the meadow of a hillside in summer.
const BARE_GROUND: [f32; 3] = [104.0, 122.0, 74.0];

/// Side of the square bins the land-cover polygons are indexed by, in metres.
///
/// Every bin keeps the polygons whose box crosses it, so a texel only tests the handful that can
/// contain it instead of every field of the stage.
const COVER_BIN_M: f64 = 48.0;

/// Samples the cover-and-relief grid aims for along the longest side of a tile.
///
/// The relief of the global providers is 30 m, and the land-cover polygons of the map are tens of
/// metres across: sampling them finer than this only costs time.
const COVER_SAMPLES_PER_TILE: f64 = 180.0;

/// Coarsest and finest step of that grid, in metres.
const COVER_MIN_STEP_M: f64 = 1.25;
const COVER_MAX_STEP_M: f64 = 16.0;

/// Sun the baked relief is lit by: from the northwest, which is the light the aerial photos of
/// the latitudes a stage is built at carry.
const SUN: [f32; 3] = [-0.42, 0.78, -0.46];

/// One polygon of the map's land cover with the colour the painter prints it in.
struct CoverZone {
    /// Ring in local metres, `[x, z]`.
    polygon: Vec<[f64; 2]>,
    /// sRGB colour of the class, jittered a little per polygon so two neighbouring fields are
    /// never the same flat tone.
    colour: [f32; 3],
    /// `[min_x, min_z, max_x, max_z]` of the ring, tested before the point-in-polygon walk.
    bbox: [f64; 4],
    area: f64,
}

/// One sample of the ground: the colour the map gives it, the factor its relief lights it by and
/// how much stone its slope shows.
#[derive(Clone, Copy)]
struct GroundSample {
    rgb: [f32; 3],
    light: f32,
    stone: f32,
}

/// Paints terrain tiles from the land cover and the relief of the stage.
pub(super) struct GroundPaint<'a> {
    /// Every polygon of the map, largest first so the smallest one containing a point is the one
    /// that decides its colour.
    zones: Vec<CoverZone>,
    /// Polygon indices overlapping each [`COVER_BIN_M`] bin of the plane.
    bins: HashMap<(i32, i32), Vec<usize>>,
    terrain: &'a ElevationGrid,
}

impl<'a> GroundPaint<'a> {
    /// Indexes the land cover of the stage: its own zones plus the conifer woods, which the OSM
    /// reader keeps in a list of their own.
    pub(super) fn new(
        land_cover: &[LandCoverZone],
        conifer_zones: &[LandCoverZone],
        terrain: &'a ElevationGrid,
    ) -> Self {
        let mut zones: Vec<CoverZone> = land_cover
            .iter()
            .chain(conifer_zones.iter())
            .enumerate()
            .filter_map(|(index, zone)| {
                let polygon: Vec<[f64; 2]> = zone
                    .polygon
                    .iter()
                    .copied()
                    .filter(|point| point[0].is_finite() && point[1].is_finite())
                    .collect();
                let (bbox, area) = ring_box_and_area(&polygon)?;
                if area <= 1.0 {
                    return None;
                }
                Some(CoverZone {
                    polygon,
                    colour: zone_colour(zone.kind, index),
                    bbox,
                    area,
                })
            })
            .collect();
        // Largest first: a point inside two polygons belongs to the smaller one, which is the one
        // painted last. Ties break on the box so the order never depends on the hash of a key.
        zones.sort_by(|a, b| {
            b.area
                .total_cmp(&a.area)
                .then_with(|| a.bbox[0].total_cmp(&b.bbox[0]))
                .then_with(|| a.bbox[1].total_cmp(&b.bbox[1]))
        });

        let mut bins: HashMap<(i32, i32), Vec<usize>> = HashMap::new();
        for (index, zone) in zones.iter().enumerate() {
            let first_x = (zone.bbox[0] / COVER_BIN_M).floor() as i32;
            let last_x = (zone.bbox[2] / COVER_BIN_M).floor() as i32;
            let first_z = (zone.bbox[1] / COVER_BIN_M).floor() as i32;
            let last_z = (zone.bbox[3] / COVER_BIN_M).floor() as i32;
            for bin_x in first_x..=last_x {
                for bin_z in first_z..=last_z {
                    bins.entry((bin_x, bin_z)).or_default().push(index);
                }
            }
        }

        Self {
            zones,
            bins,
            terrain,
        }
    }

    /// `true` when no land-cover polygon of the stage is known: the tiles are still painted, and
    /// the journal says the look is the generic meadow.
    pub(super) fn is_empty(&self) -> bool {
        self.zones.is_empty()
    }

    /// Paints the tile `plan` asks for and returns it as RGBA PNG bytes, at the side the plan
    /// already carries, so the metres per texel are the ones of the band the tile falls in.
    pub(super) fn paint(&self, plan: &TerrainTilePlan) -> Option<Vec<u8>> {
        let side = plan.texture_side.max(4);
        let [x0, z0, x1, z1] = plan.local_rect;
        let span_x = (x1 - x0).max(0.5);
        let span_z = (z1 - z0).max(0.5);
        let step_m = (span_x.max(span_z) / COVER_SAMPLES_PER_TILE)
            .clamp(COVER_MIN_STEP_M, COVER_MAX_STEP_M);
        let columns = ((span_x / step_m).ceil() as usize + 1).max(2);
        let rows = ((span_z / step_m).ceil() as usize + 1).max(2);
        let mut grid = Vec::with_capacity(columns * rows);
        for row in 0..rows {
            let z = z0 + row as f64 * step_m;
            for column in 0..columns {
                let x = x0 + column as f64 * step_m;
                grid.push(self.sample(x, z));
            }
        }

        let side_usize = side as usize;
        let mut rgba = vec![0_u8; side_usize * side_usize * 4];
        let texel_x = span_x / f64::from(side);
        let texel_z = span_z / f64::from(side);
        for row in 0..side_usize {
            let z = z0 + (row as f64 + 0.5) * texel_z;
            let fz = ((z - z0) / step_m) as f32;
            for column in 0..side_usize {
                let x = x0 + (column as f64 + 0.5) * texel_x;
                let fx = ((x - x0) / step_m) as f32;
                let ground = bilinear(&grid, columns, rows, fx, fz);
                let rgb = self.texel_colour(x, z, ground);
                let base = (row * side_usize + column) * 4;
                rgba[base] = rgb[0];
                rgba[base + 1] = rgb[1];
                rgba[base + 2] = rgb[2];
                rgba[base + 3] = 255;
            }
        }
        encode_png(side, side, &rgba)
    }

    /// Colour and light of the ground at one grid node.
    fn sample(&self, x: f64, z: f64) -> GroundSample {
        let ground = self.terrain.sample_with_normal(x, z);
        let normal = ground.normal;
        let lit = normal[0] * SUN[0] + normal[1] * SUN[1] + normal[2] * SUN[2];
        // The flat ground is what the colour already is; a slope facing away from the sun loses a
        // fifth of its light and one facing it gains as much, which is how a photo of a hillside
        // reads the folds of the relief.
        let light = 1.0 + 0.30 * (lit - SUN[1]);
        GroundSample {
            rgb: self.cover_at(x, z),
            light: light.clamp(0.62, 1.24),
            stone: slope_stone(f64::from(normal[1])),
        }
    }

    /// Colour the map gives the ground at `(x, z)`.
    fn cover_at(&self, x: f64, z: f64) -> [f32; 3] {
        let bin = (
            (x / COVER_BIN_M).floor() as i32,
            (z / COVER_BIN_M).floor() as i32,
        );
        let mut colour = BARE_GROUND;
        let Some(indices) = self.bins.get(&bin) else {
            return colour;
        };
        for &index in indices {
            let zone = &self.zones[index];
            if x < zone.bbox[0] || x > zone.bbox[2] || z < zone.bbox[1] || z > zone.bbox[3] {
                continue;
            }
            if point_in_ring(&zone.polygon, x, z) {
                colour = zone.colour;
            }
        }
        colour
    }

    /// Colour of one texel: the ground colour under it, broken up by the patches of one field to
    /// the next, the clumps of its vegetation and a grain at the texel scale, plus the rock a
    /// steep face shows.
    fn texel_colour(&self, x: f64, z: f64, ground: GroundSample) -> [u8; 3] {
        // Patches of one field to the next: tens of metres across, the scale a photo of farmland
        // reads at. It is a function of the position on the ground and not of the tile, so two
        // neighbouring tiles continue each other instead of showing their edge.
        let patch = fbm(x, z, 64.0, 2, 0x51ed_2701);
        // Clumps of scrub and bare earth between them: metres across, what a meadow is made of.
        let clump = fbm(x, z, 5.5, 4, 0x1b87_3593);
        // Tufts, and the grain the texel size can carry, so the ground never bands.
        let tuft = value_noise(x, z, 0.85, 0x9e37_79b9);
        let grain = value_noise(x, z, 0.31, 0x27d4_eb2d);
        let mottle = (0.88 + 0.24 * patch) * (0.86 + 0.28 * clump) * (0.92 + 0.16 * tuft)
            * (0.96 + 0.08 * grain);

        // Dry ground reads yellower than the green of a watered meadow, and it is the patch scale
        // that decides which of the two this texel is.
        let dryness = ((patch - 0.45) * 1.4).clamp(0.0, 1.0) as f32;
        let mut base = ground.rgb;
        base[0] += 26.0 * dryness * (base[0] / 255.0 + 0.4);
        base[1] += 4.0 * dryness;
        base[2] -= 12.0 * dryness * (0.4 + base[2] / 255.0);

        let mut rgb = [
            base[0] * mottle * ground.light,
            base[1] * mottle * ground.light,
            base[2] * mottle * ground.light,
        ];
        // A face the relief grid says is steep shows its stone through the vegetation.
        if ground.stone > 0.0 {
            let stone = cover_colour(LandCoverKind::Rock);
            for channel in 0..3 {
                rgb[channel] += (stone[channel] * (0.9 + 0.2 * clump) - rgb[channel]) * ground.stone;
            }
        }
        [
            rgb[0].clamp(0.0, 255.0).round() as u8,
            rgb[1].clamp(0.0, 255.0).round() as u8,
            rgb[2].clamp(0.0, 255.0).round() as u8,
        ]
    }
}

/// How much stone the ground shows on a face of normal height `ny`: none on a gentle slope, up to
/// three quarters on a face steeper than a talud of earth would hold.
///
/// `1 - ny` grows with the slope: `0.10` is a 45 % grade, `0.29` a one-to-one face and `0.5` a
/// cliff of two to one.
fn slope_stone(ny: f64) -> f32 {
    let steep = ((1.0 - ny.clamp(0.0, 1.0)) - 0.10) / 0.25;
    (steep.clamp(0.0, 1.0) * 0.75) as f32
}

/// One texture per plan, in the order the plans come, ready to be bound to the meshes of the
/// stage. A tile whose PNG cannot be encoded is left out, and keeps the grass material it has.
///
/// The work is split over the pool the caller has installed: the tiles are independent and each
/// one costs a second or so of painting and encoding at the sharpest band.
pub(super) fn paint_tiles(
    plans: &[TerrainTilePlan],
    paint: &GroundPaint<'_>,
    plain: bool,
) -> Vec<TerrainTileTexture> {
    use rayon::prelude::*;
    let painted: Vec<Option<TerrainTileTexture>> = plans
        .par_iter()
        .map(|plan| {
            let bytes = paint.paint(plan)?;
            Some(TerrainTileTexture {
                cell_x: plan.cell_x,
                cell_z: plan.cell_z,
                slot: plan.slot,
                material: plan.material.clone(),
                texture_name: plan.texture_name.clone(),
                tile_size_m: plan.tile_size_m() as f32,
                bytes,
                plain,
                synthetic: true,
            })
        })
        .collect();
    painted.into_iter().flatten().collect()
}

/// Colour of a land-cover class before the per-polygon jitter, sRGB.
fn cover_colour(kind: LandCoverKind) -> [f32; 3] {
    match kind {
        // A closed canopy reads darker and greener than a meadow from the air.
        LandCoverKind::Forest => [72.0, 92.0, 57.0],
        LandCoverKind::Grass => [112.0, 128.0, 76.0],
        LandCoverKind::Rock => [136.0, 131.0, 120.0],
        // Not the mirror blue of a lake: the water bodies of the stage are meshes of their own and
        // what shows around them is damp ground.
        LandCoverKind::Water => [74.0, 94.0, 98.0],
        LandCoverKind::Sand => [182.0, 170.0, 138.0],
        LandCoverKind::Urban => [126.0, 122.0, 114.0],
    }
}

/// Colour of one polygon: the colour of its class with a small, stable shift in tone, so two
/// neighbouring fields of the same class are not the same flat green.
fn zone_colour(kind: LandCoverKind, index: usize) -> [f32; 3] {
    let base = cover_colour(kind);
    let jitter = hash_unit(index as i32, 0x2545_f491, 0x7feb_352d);
    let luminance = 0.88 + 0.24 * jitter;
    let warm = (jitter - 0.5) * 14.0;
    [
        base[0] * luminance + warm,
        base[1] * luminance + warm * 0.4,
        base[2] * luminance - warm * 0.2,
    ]
}

/// Box `[min_x, min_z, max_x, max_z]` and absolute area of the ring, `None` when it has fewer
/// than three points or no area at all.
fn ring_box_and_area(ring: &[[f64; 2]]) -> Option<([f64; 4], f64)> {
    if ring.len() < 3 {
        return None;
    }
    let mut bbox = [
        f64::INFINITY,
        f64::INFINITY,
        f64::NEG_INFINITY,
        f64::NEG_INFINITY,
    ];
    for point in ring {
        bbox[0] = bbox[0].min(point[0]);
        bbox[1] = bbox[1].min(point[1]);
        bbox[2] = bbox[2].max(point[0]);
        bbox[3] = bbox[3].max(point[1]);
    }
    let mut twice = 0.0;
    for index in 0..ring.len() {
        let a = ring[index];
        let b = ring[(index + 1) % ring.len()];
        twice += a[0] * b[1] - b[0] * a[1];
    }
    let area = (twice * 0.5).abs();
    area.is_finite().then_some((bbox, area))
}

/// Ray casting over the ring: `true` when `(x, z)` is inside it.
fn point_in_ring(ring: &[[f64; 2]], x: f64, z: f64) -> bool {
    let mut inside = false;
    let mut previous = ring[ring.len() - 1];
    for point in ring {
        let (a, b) = (previous, *point);
        if (a[1] > z) != (b[1] > z) {
            let crossing = a[0] + (z - a[1]) / (b[1] - a[1]) * (b[0] - a[0]);
            if x < crossing {
                inside = !inside;
            }
        }
        previous = b;
    }
    inside
}

/// Bilinear read of the grid at grid coordinates `(fx, fz)`.
fn bilinear(grid: &[GroundSample], columns: usize, rows: usize, fx: f32, fz: f32) -> GroundSample {
    let fx = fx.clamp(0.0, (columns - 1) as f32);
    let fz = fz.clamp(0.0, (rows - 1) as f32);
    let x0 = (fx.floor() as usize).min(columns - 1);
    let z0 = (fz.floor() as usize).min(rows - 1);
    let x1 = (x0 + 1).min(columns - 1);
    let z1 = (z0 + 1).min(rows - 1);
    let tx = fx - x0 as f32;
    let tz = fz - z0 as f32;
    let a = grid[z0 * columns + x0];
    let b = grid[z0 * columns + x1];
    let c = grid[z1 * columns + x0];
    let d = grid[z1 * columns + x1];
    let mut rgb = [0.0_f32; 3];
    for channel in 0..3 {
        let top = a.rgb[channel] + (b.rgb[channel] - a.rgb[channel]) * tx;
        let bottom = c.rgb[channel] + (d.rgb[channel] - c.rgb[channel]) * tx;
        rgb[channel] = top + (bottom - top) * tz;
    }
    let top = a.light + (b.light - a.light) * tx;
    let bottom = c.light + (d.light - c.light) * tx;
    let light = top + (bottom - top) * tz;
    let top = a.stone + (b.stone - a.stone) * tx;
    let bottom = c.stone + (d.stone - c.stone) * tx;
    GroundSample {
        rgb,
        light,
        stone: top + (bottom - top) * tz,
    }
}

/// Hash of a lattice point in `[0, 1)`; the same position on the ground always gives the same
/// value, whichever tile asks for it.
fn hash_unit(x: i32, z: i32, seed: u32) -> f32 {
    let mut h = (x as u32)
        .wrapping_mul(0x27d4_eb2d)
        .wrapping_add((z as u32).wrapping_mul(0x1656_67b1))
        ^ seed.wrapping_mul(0x9e37_79b9);
    h ^= h >> 15;
    h = h.wrapping_mul(0x85eb_ca6b);
    h ^= h >> 13;
    h = h.wrapping_mul(0xc2b2_ae35);
    h ^= h >> 16;
    (h & 0x00ff_ffff) as f32 / 16_777_215.0
}

/// Value noise of `cell_m` metres per lattice cell at `(x, z)`, in `[0, 1]`.
fn value_noise(x: f64, z: f64, cell_m: f64, seed: u32) -> f32 {
    let u = x / cell_m;
    let v = z / cell_m;
    let xi = u.floor();
    let zi = v.floor();
    let tx = (u - xi) as f32;
    let tz = (v - zi) as f32;
    let sx = tx * tx * (3.0 - 2.0 * tx);
    let sz = tz * tz * (3.0 - 2.0 * tz);
    let (xi, zi) = (xi as i32, zi as i32);
    let a = hash_unit(xi, zi, seed);
    let b = hash_unit(xi + 1, zi, seed);
    let c = hash_unit(xi, zi + 1, seed);
    let d = hash_unit(xi + 1, zi + 1, seed);
    let top = a + (b - a) * sx;
    let bottom = c + (d - c) * sx;
    top + (bottom - top) * sz
}

/// Sum of octaves of [`value_noise`], each one at half the cell of the one before.
fn fbm(x: f64, z: f64, cell_m: f64, octaves: u32, seed: u32) -> f32 {
    let mut sum = 0.0;
    let mut weight = 0.0;
    let mut amplitude = 1.0;
    let mut cell = cell_m.max(0.05);
    for octave in 0..octaves {
        sum += amplitude * value_noise(x, z, cell, seed.wrapping_add(octave * 7919));
        weight += amplitude;
        amplitude *= 0.5;
        cell *= 0.5;
    }
    sum / weight.max(f32::EPSILON)
}

/// PNG of an RGBA8 buffer.
fn encode_png(width: u32, height: u32, rgba: &[u8]) -> Option<Vec<u8>> {
    let mut bytes = Vec::new();
    {
        let mut encoder = png::Encoder::new(&mut bytes, width, height);
        encoder.set_color(png::ColorType::Rgba);
        encoder.set_depth(png::BitDepth::Eight);
        let mut writer = encoder.write_header().ok()?;
        writer.write_image_data(rgba).ok()?;
    }
    Some(bytes)
}

#[cfg(test)]
mod tests {
    use super::*;
    use terracorsa_core_geo::types::BoundingBox;
    use terracorsa_core_geo::TerrainPhotoBand;

    fn flat_grid(origin_x: f64, origin_z: f64, cells: usize, step: f64, height: f32) -> ElevationGrid {
        ElevationGrid::new(
            cells,
            cells,
            origin_x,
            origin_z,
            step,
            step,
            vec![height; cells * cells],
            None,
        )
        .expect("grid")
    }

    fn plan(rect: [f64; 4], band: TerrainPhotoBand, side: u32) -> TerrainTilePlan {
        let material = format!(
            "terrain_r{}c{}",
            rect[0] as i32 / 600,
            rect[1] as i32 / 600
        );
        TerrainTilePlan {
            cell_x: (rect[0] / 600.0).floor() as i32,
            cell_z: (rect[1] / 600.0).floor() as i32,
            slot: terracorsa_ac_formats::TerrainTileSlot::WHOLE_CELL,
            texture_name: format!("{material}.png"),
            material,
            bbox: BoundingBox::new(40.0, -1.0, 40.01, -0.99).expect("bbox"),
            local_rect: rect,
            route_distance_m: 10.0,
            band,
            near_route: band == TerrainPhotoBand::Near,
            texture_side: side,
            meters_per_pixel: (rect[2] - rect[0]) / f64::from(side),
            grid_level: 16,
        }
    }

    fn zone(kind: LandCoverKind, polygon: Vec<[f64; 2]>) -> LandCoverZone {
        LandCoverZone {
            id: 0,
            polygon,
            kind,
            name: None,
        }
    }

    fn decode(bytes: &[u8]) -> (u32, u32, Vec<u8>) {
        let decoder = png::Decoder::new(std::io::Cursor::new(bytes));
        let mut reader = decoder.read_info().expect("png header");
        let info = reader.info();
        let (width, height) = (info.width, info.height);
        let mut out = vec![0_u8; reader.output_buffer_size().expect("png buffer")];
        reader.next_frame(&mut out).expect("png frame");
        (width, height, out)
    }

    /// The rule of the module: without a photo the tile is painted at the side of its band, so a
    /// 300 m quarter of a cell next to the route lands at the 15 cm of the photo band.
    #[test]
    fn a_tile_without_photo_is_painted_at_the_sharpness_of_its_band() {
        let grid = flat_grid(-600.0, -600.0, 64, 30.0, 800.0);
        let paint = GroundPaint::new(&[], &[], &grid);
        let near = plan([0.0, 0.0, 300.0, 300.0], TerrainPhotoBand::Near, 2048);
        let far = plan([600.0, 600.0, 1200.0, 1200.0], TerrainPhotoBand::Far, 512);
        for tile in [near, far] {
            let bytes = paint.paint(&tile).expect("painted tile");
            let (width, height, rgba) = decode(&bytes);
            assert_eq!((width, height), (tile.texture_side, tile.texture_side));
            assert_eq!(rgba.len(), (width * height * 4) as usize);
            let metres_per_texel = tile.tile_size_m() / f64::from(width);
            assert!(
                metres_per_texel <= tile.band.meters_per_pixel() * 1.05,
                "{} m/texel is coarser than the {:?} band asks for",
                metres_per_texel,
                tile.band
            );
        }
        let near_texel = 300.0_f64 / 2048.0;
        assert!(
            near_texel < 0.16,
            "the near band has to be as fine as a photo: {near_texel} m"
        );
    }

    /// A flat colour would be as bad as the grass tile it replaces: the ground has to carry
    /// mottling the texel size can show.
    #[test]
    fn the_painted_ground_is_not_a_flat_colour() {
        let grid = flat_grid(-600.0, -600.0, 64, 30.0, 800.0);
        let paint = GroundPaint::new(&[], &[], &grid);
        let bytes = paint
            .paint(&plan([0.0, 0.0, 300.0, 300.0], TerrainPhotoBand::Near, 256))
            .expect("painted tile");
        let (_, _, rgba) = decode(&bytes);
        let greens: Vec<i32> = rgba.chunks_exact(4).map(|texel| i32::from(texel[1])).collect();
        let mean = greens.iter().sum::<i32>() as f64 / greens.len() as f64;
        let variance = greens
            .iter()
            .map(|value| (f64::from(*value) - mean) * (f64::from(*value) - mean))
            .sum::<f64>()
            / greens.len() as f64;
        assert!(variance > 4.0, "the ground came out flat: {variance}");
        // Two neighbours of the same stage never share their bytes: each one is painted from its
        // own ground.
        let other = paint
            .paint(&plan([300.0, 0.0, 600.0, 300.0], TerrainPhotoBand::Near, 256))
            .expect("painted tile");
        assert_ne!(bytes, other);
    }

    /// Same stage twice, same bytes: the painter may not read anything that a run can order
    /// differently.
    #[test]
    fn painting_a_tile_twice_gives_the_same_bytes() {
        let grid = flat_grid(-600.0, -600.0, 64, 30.0, 800.0);
        let zones = vec![zone(
            LandCoverKind::Forest,
            vec![[10.0, 10.0], [120.0, 10.0], [120.0, 120.0], [10.0, 120.0]],
        )];
        let first = GroundPaint::new(&zones, &[], &grid);
        let second = GroundPaint::new(&zones, &[], &grid);
        let plan = plan([0.0, 0.0, 300.0, 300.0], TerrainPhotoBand::Near, 128);
        assert_eq!(
            first.paint(&plan).expect("painted"),
            second.paint(&plan).expect("painted")
        );
    }

    /// The map decides the colour: a wood is darker than the generic meadow, and that meadow is
    /// what ground nobody mapped gets.
    #[test]
    fn land_cover_decides_the_colour_of_the_ground() {
        let grid = flat_grid(-600.0, -600.0, 64, 30.0, 800.0);
        let bare = GroundPaint::new(&[], &[], &grid);
        let wooded = GroundPaint::new(
            &[zone(
                LandCoverKind::Forest,
                vec![[0.0, 0.0], [300.0, 0.0], [300.0, 300.0], [0.0, 300.0]],
            )],
            &[],
            &grid,
        );
        let plan = plan([0.0, 0.0, 300.0, 300.0], TerrainPhotoBand::Near, 64);
        let mean_green = |paint: &GroundPaint<'_>| {
            let bytes = paint.paint(&plan).expect("painted");
            let (_, _, rgba) = decode(&bytes);
            rgba.chunks_exact(4)
                .map(|texel| f64::from(texel[1]))
                .sum::<f64>()
                / (rgba.len() / 4) as f64
        };
        let bare_green = mean_green(&bare);
        let wooded_green = mean_green(&wooded);
        assert!(
            wooded_green < bare_green - 8.0,
            "a wood did not come out darker than the meadow: {wooded_green} vs {bare_green}"
        );
        assert!(bare.is_empty());
    }

    /// A steep face shows stone instead of the green of its class.
    #[test]
    fn a_steep_face_shows_stone() {
        let steep = ElevationGrid::new(
            64,
            64,
            -150.0,
            -150.0,
            8.0,
            8.0,
            (0..64 * 64).map(|i| (i % 64) as f32 * 6.0).collect(),
            None,
        )
        .expect("grid");
        let paint = GroundPaint::new(&[], &[], &steep);
        assert!(
            paint.sample(0.0, 0.0).stone > 0.1,
            "a 6 m rise every 8 m is not read as a steep face"
        );
        let level = flat_grid(-150.0, -150.0, 64, 4.0, 800.0);
        let level_paint = GroundPaint::new(&[], &[], &level);
        assert_eq!(level_paint.sample(0.0, 0.0).stone, 0.0);
    }

    /// The tiles come back bound to the material of their own plan and flagged as painted, which
    /// is what keeps the rest of the build from reading them as photographs.
    #[test]
    fn painted_tiles_carry_their_material_and_are_flagged() {
        let grid = flat_grid(-600.0, -600.0, 64, 30.0, 800.0);
        let paint = GroundPaint::new(&[], &[], &grid);
        let plans = [
            plan([0.0, 0.0, 300.0, 300.0], TerrainPhotoBand::Near, 64),
            plan([600.0, 600.0, 1200.0, 1200.0], TerrainPhotoBand::Far, 32),
        ];
        let tiles = paint_tiles(&plans, &paint, false);
        assert_eq!(tiles.len(), plans.len());
        for (tile, plan) in tiles.iter().zip(plans.iter()) {
            assert!(tile.synthetic, "a painted tile has to say it is not a photo");
            assert_eq!(tile.material, plan.material);
            assert_eq!(tile.texture_name, plan.texture_name);
            assert_eq!(tile.slot, plan.slot);
            assert!(!tile.plain);
            assert_eq!(
                f64::from(tile.tile_size_m),
                plan.tile_size_m(),
                "the detail layers repeat over the ground of the tile"
            );
        }
    }
}
