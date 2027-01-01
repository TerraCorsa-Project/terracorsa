// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 TerraCorsa Contributors

//! Measuring quantized asphalt tones from aerial orthophotos.
//!
//! Each drivable asphalt road is sampled inside its carriageway (strictly outside the 40 cm
//! border and centreline marking bands) over ~50 m stretches, rejecting shadows and saturated
//! non-asphalt pixels (trees, cars). Stretch medians are quantized into at most 5 tones, smoothed
//! against <80 m jumps, and kept uniform across junctions.

use std::cell::RefCell;
use std::collections::{HashMap, VecDeque};

use terracorsa_ac_formats::{decode_image_rgba8, TerrainTileSlot, TerrainTileTexture};
use terracorsa_core_geo::proj::LocalProjection;
use terracorsa_core_geo::providers::ortho::ORTHO_MISSING_TILE_RGB;
use terracorsa_road_solver::surface::plan::{assign_asphalt_tones, AsphaltToneReport, PlanPoint, PlanWay};

use crate::marking_detect::PhotoSampler;

/// Lateral margin (metres) around the carriageway edges and centreline excluded to avoid paint.
pub const MARKING_EXCLUSION_M: f64 = 0.40;
/// Longitudinal sampling step (metres) inside each stretch.
const SAMPLE_STEP_M: f64 = 2.0;
/// Minimum valid samples required to accept a ~50 m stretch measurement.
const MIN_STRETCH_SAMPLES: usize = 4;

/// Spanish names of the 5 quantized tones for the build journal.
pub const ASPHALT_TONE_LABELS: [&str; 5] = ["nuevo", "oscuro", "medio", "claro", "muy gastado"];

/// Filters one RGB pixel, returning its Rec.601 luma when it looks like unshaded asphalt.
pub fn filter_asphalt_luma(rgb: [u8; 3]) -> Option<f32> {
    let r = f32::from(rgb[0]);
    let g = f32::from(rgb[1]);
    let b = f32::from(rgb[2]);
    let luma = 0.299 * r + 0.587 * g + 0.114 * b;
    let max_c = r.max(g).max(b);
    let min_c = r.min(g).min(b);
    let chroma = max_c - min_c;
    // Reject saturated features (green trees, coloured cars, red roofs).
    if chroma > 28.0 || (max_c > 0.0 && chroma / max_c > 0.25) {
        return None;
    }
    // Reject deep pitch-black shadows and bright road paint / white van roofs.
    if !(45.0..=215.0).contains(&luma) {
        return None;
    }
    Some(luma)
}

/// Quantizes an aerial-photo asphalt luminance (`0..=255`) into 5 tone buckets (`0..=4`).
pub fn quantize_asphalt_luma(luma: f32) -> u8 {
    if luma < 105.0 {
        0
    } else if luma < 132.0 {
        1
    } else if luma < 154.0 {
        2
    } else if luma < 172.0 {
        3
    } else {
        4
    }
}

/// Computes the median luminance of a stretch after discarding relative shadows (`< 0.50 * p80`).
pub fn median_without_shadows(lumas: &mut Vec<f32>) -> Option<f32> {
    if lumas.len() < MIN_STRETCH_SAMPLES {
        return None;
    }
    lumas.sort_by(f32::total_cmp);
    let p80 = lumas[((lumas.len() - 1) * 4) / 5];
    let shadow_cutoff = 0.50 * p80;
    lumas.retain(|&v| v >= shadow_cutoff);
    if lumas.len() < MIN_STRETCH_SAMPLES {
        return None;
    }
    let mid = lumas.len() / 2;
    if lumas.len() % 2 == 1 {
        Some(lumas[mid])
    } else {
        Some(0.5 * (lumas[mid - 1] + lumas[mid]))
    }
}

/// Generates interior carriageway sample points (`0.40 m < |t| < half_width - 0.40 m`) along
/// `pts`.
pub fn sample_points_for_stretch(pts: &[PlanPoint], carriageway_m: f64) -> Vec<PlanPoint> {
    let mut out = Vec::new();
    if pts.len() < 2 {
        return out;
    }
    let half_w = carriageway_m * 0.5;
    let t_min = MARKING_EXCLUSION_M;
    let t_max = half_w - MARKING_EXCLUSION_M;
    if t_max <= t_min + 0.02 {
        return out;
    }
    let offsets = [
        t_min + (t_max - t_min) * 0.25,
        t_min + (t_max - t_min) * 0.50,
        t_min + (t_max - t_min) * 0.75,
    ];

    for seg in pts.windows(2) {
        let dx = seg[1][0] - seg[0][0];
        let dz = seg[1][1] - seg[0][1];
        let len = (dx * dx + dz * dz).sqrt();
        if len < 0.1 {
            continue;
        }
        let steps = (len / SAMPLE_STEP_M).ceil().max(1.0) as usize;
        // Right-hand normal (-dz, dx) / len
        let nx = -dz / len;
        let nz = dx / len;
        for step in 0..steps {
            let f = (step as f64 + 0.5) / steps as f64;
            let cx = seg[0][0] + dx * f;
            let cz = seg[0][1] + dz * f;
            for &off in &offsets {
                out.push([cx + nx * off, cz + nz * off]);
                out.push([cx - nx * off, cz - nz * off]);
            }
        }
    }
    out
}

/// Measures, smooths (`< 80 m`), junction-guards, and applies quantized asphalt tones (`0..=4`)
/// to `ways` using `sampler`.
pub fn measure_asphalt_tones_from_sampler(
    ways: &mut Vec<PlanWay>,
    proj: &LocalProjection,
    sampler: &dyn PhotoSampler,
) -> AsphaltToneReport {
    assign_asphalt_tones(ways, |pts, width_m| {
        let sample_pts = sample_points_for_stretch(pts, width_m);
        let mut lumas = Vec::with_capacity(sample_pts.len());
        for p in sample_pts {
            let (lat, lon) = proj.unproject(p[0], p[1]);
            if let Some(rgb) = sampler.sample_lat_lon(lat, lon) {
                if let Some(luma) = filter_asphalt_luma(rgb) {
                    lumas.push(luma);
                }
            }
        }
        median_without_shadows(&mut lumas).map(quantize_asphalt_luma)
    })
}

struct DecodedTile {
    cell: (i32, i32),
    slot: TerrainTileSlot,
    width: u32,
    height: u32,
    rgba: Vec<u8>,
}

/// Bounded-memory [`PhotoSampler`] over corridor [`TerrainTileTexture`] PNGs, decoding at most a
/// small LRU window of tiles as road chains traverse them.
pub struct TerrainTileSampler<'a> {
    proj: &'a LocalProjection,
    cell_size_m: f64,
    /// Photos of each cell: the whole cell, or the quarters a cell next to the route is cut into.
    by_cell: HashMap<(i32, i32), Vec<(&'a TerrainTileTexture, bool)>>,
    cache: RefCell<VecDeque<DecodedTile>>,
}

impl<'a> TerrainTileSampler<'a> {
    const MAX_DECODED_TILES: usize = 4;

    pub fn new(
        proj: &'a LocalProjection,
        cell_size_m: f64,
        tiles: &'a [TerrainTileTexture],
        available_by_cell: &HashMap<(i32, i32), bool>,
    ) -> Self {
        let mut by_cell: HashMap<(i32, i32), Vec<(&TerrainTileTexture, bool)>> = HashMap::new();
        for tile in tiles {
            // Painted ground never saw a road: only a photo can say which tone the tarmac is.
            if tile.synthetic {
                continue;
            }
            let cell = (tile.cell_x, tile.cell_z);
            let avail = available_by_cell.get(&cell).copied().unwrap_or(true);
            by_cell.entry(cell).or_default().push((tile, avail));
        }
        Self {
            proj,
            cell_size_m: cell_size_m.max(1.0),
            by_cell,
            cache: RefCell::new(VecDeque::with_capacity(Self::MAX_DECODED_TILES)),
        }
    }

    fn sample_local(&self, x: f64, z: f64) -> Option<[u8; 3]> {
        let cx = (x / self.cell_size_m).floor() as i32;
        let cz = (z / self.cell_size_m).floor() as i32;
        let candidates = self.by_cell.get(&(cx, cz))?;
        // The photo of the cell that actually covers the point: a quarter of a cut cell, or the
        // whole cell when it was not cut.
        let (tile, available) = *candidates
            .iter()
            .find(|(tile, _)| {
                let [x0, z0, x1, z1] = tile.slot.local_rect(cx, cz, self.cell_size_m);
                x >= x0 && x < x1 && z >= z0 && z < z1
            })
            .or_else(|| candidates.first())?;
        let [x0, z0, x1, z1] = tile.slot.local_rect(cx, cz, self.cell_size_m);
        let fx = ((x - x0) / (x1 - x0)).clamp(0.0, 0.999_999);
        let fz = ((z - z0) / (z1 - z0)).clamp(0.0, 0.999_999);

        let mut cache = self.cache.borrow_mut();
        let pos = if let Some(idx) = cache
            .iter()
            .position(|entry| entry.cell == (cx, cz) && entry.slot == tile.slot)
        {
            idx
        } else {
            let (width, height, rgba) = decode_image_rgba8(&tile.bytes).ok()?;
            if width == 0 || height == 0 {
                return None;
            }
            if cache.len() >= Self::MAX_DECODED_TILES {
                cache.pop_front();
            }
            cache.push_back(DecodedTile {
                cell: (cx, cz),
                slot: tile.slot,
                width,
                height,
                rgba,
            });
            cache.len() - 1
        };
        let entry = &cache[pos];
        let col = ((fx * f64::from(entry.width)) as u32).min(entry.width - 1);
        let row = ((fz * f64::from(entry.height)) as u32).min(entry.height - 1);
        let base = ((row * entry.width + col) * 4) as usize;
        let px = [entry.rgba[base], entry.rgba[base + 1], entry.rgba[base + 2]];
        if !available && px == ORTHO_MISSING_TILE_RGB {
            return None;
        }
        Some(px)
    }
}

impl PhotoSampler for TerrainTileSampler<'_> {
    fn sample_lat_lon(&self, lat: f64, lon: f64) -> Option<[u8; 3]> {
        let [x, z] = self.proj.project(lat, lon);
        self.sample_local(x, z)
    }
}

/// Formats the 5 tone counts for the build log.
pub fn format_asphalt_tone_summary(report: &AsphaltToneReport) -> String {
    let total_runs: usize = report.run_counts.iter().sum();
    let total_segments: usize = report.segment_counts.iter().sum();
    let parts: Vec<String> = ASPHALT_TONE_LABELS
        .iter()
        .enumerate()
        .map(|(i, label)| format!("{label}: {}", report.run_counts[i]))
        .collect();
    format!(
        "{total_runs} tramos ({total_segments} segmentos) · {}",
        parts.join(", ")
    )
}

#[cfg(test)]
mod tests {
    use super::*;
    use terracorsa_road_solver::types::{HighwayKind, MeshMaterial};

    struct FnSampler<F>(F);
    impl<F> PhotoSampler for FnSampler<F>
    where
        F: Fn(f64, f64) -> Option<[u8; 3]>,
    {
        fn sample_lat_lon(&self, lat: f64, lon: f64) -> Option<[u8; 3]> {
            (self.0)(lat, lon)
        }
    }

    fn asphalt_way(points: &[[f64; 2]], on_route: bool) -> PlanWay {
        PlanWay {
            points: points.to_vec(),
            heights: Vec::new(),
            footpath: false,
            kind: HighwayKind::Secondary,
            oneway: false,
            bridge: false,
            material: MeshMaterial::Asphalt,
            on_route,
            carriageway_m: 6.0,
            shoulder_m: 1.0,
            verge_m: 2.5,
            verge_widths: Vec::new(),
            sidewalk_m: [0.0, 0.0],
            parking_m: [0.0, 0.0],
            trim_m: Vec::new(),
        }
    }

    #[test]
    fn two_halves_of_distinct_gray_produce_two_tones_and_shadow_does_not_shift_tone() {
        let proj = LocalProjection::new(40.19, -5.53).unwrap();
        let mut ways = vec![asphalt_way(&[[0.0, 0.0], [400.0, 0.0]], true)];

        // Half 1 (x < 200): dark asphalt [80, 80, 80] -> tone 0.
        // Half 2 (x >= 200): pale asphalt [160, 160, 160] -> tone 3, with a shadow [55, 55, 55]
        // across x in [250..270] and green foliage [30, 120, 35] across x in [310..325].
        let sampler = FnSampler(|lat, lon| {
            let [x, _z] = proj.project(lat, lon);
            if x < 200.0 {
                Some([80, 80, 80])
            } else if (250.0..270.0).contains(&x) {
                Some([55, 55, 55])
            } else if (310.0..325.0).contains(&x) {
                Some([30, 120, 35])
            } else {
                Some([160, 160, 160])
            }
        });

        let report = measure_asphalt_tones_from_sampler(&mut ways, &proj, &sampler);
        assert_eq!(ways.len(), 2, "expected exact split between the two halves: {ways:?}");
        assert_eq!(ways[0].material, MeshMaterial::AsphaltTone(0));
        assert_eq!(ways[1].material, MeshMaterial::AsphaltTone(3));
        assert!(report.stretch_counts[0] >= 3);
        assert!(report.stretch_counts[3] >= 3);
        assert_eq!(report.segment_counts[0], 1);
        assert_eq!(report.segment_counts[3], 1);
    }

    #[test]
    fn without_photo_roads_keep_default_gray() {
        let proj = LocalProjection::new(40.19, -5.53).unwrap();
        let mut ways = vec![asphalt_way(&[[0.0, 0.0], [200.0, 0.0]], true)];
        let sampler = FnSampler(|_, _| None);
        let report = measure_asphalt_tones_from_sampler(&mut ways, &proj, &sampler);
        assert_eq!(report, AsphaltToneReport::default());
        assert_eq!(ways.len(), 1);
        assert_eq!(ways[0].material, MeshMaterial::Asphalt);
    }

    #[test]
    fn edge_and_center_paint_are_excluded_from_asphalt_sampling() {
        let proj = LocalProjection::new(40.19, -5.53).unwrap();
        let mut ways = vec![asphalt_way(&[[0.0, 0.0], [150.0, 0.0]], true)];
        // Paint bright white [250, 250, 250] on centerlines (|z| <= 0.35) and edges (|z| >= 2.65),
        // and dark asphalt [85, 85, 85] inside the lanes.
        let sampler = FnSampler(|lat, lon| {
            let [_x, z] = proj.project(lat, lon);
            if z.abs() <= 0.35 || z.abs() >= 2.65 {
                Some([250, 250, 250])
            } else {
                Some([85, 85, 85])
            }
        });
        measure_asphalt_tones_from_sampler(&mut ways, &proj, &sampler);
        assert_eq!(ways[0].material, MeshMaterial::AsphaltTone(0));
    }

    /// A tiny PNG of one colour, so a sampler that does read a tile gets a tone out of it.
    fn png_of(width: u32, height: u32, rgb: [u8; 3]) -> Vec<u8> {
        let mut data = Vec::with_capacity((width * height * 3) as usize);
        for _ in 0..width * height {
            data.extend_from_slice(&rgb);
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

    /// Painted ground never saw the tarmac: the tone of a stage without photos is not read off it,
    /// while the very same bytes marked as a photo do reach the sampler.
    #[test]
    fn a_painted_tile_is_not_read_for_the_asphalt_tone() {
        let proj = LocalProjection::new(40.19, -5.53).unwrap();
        let tile = |synthetic: bool| TerrainTileTexture {
            cell_x: 0,
            cell_z: 0,
            slot: terracorsa_ac_formats::TerrainTileSlot::WHOLE_CELL,
            material: "terrain_r0c0".to_string(),
            texture_name: "terrain_r0c0.png".to_string(),
            tile_size_m: 600.0,
            bytes: png_of(8, 8, [96, 96, 96]),
            plain: false,
            synthetic,
        };
        // The projection origin is the centre of the box, so this point falls in cell (0, 0).
        let photographed = [tile(false)];
        let photo = TerrainTileSampler::new(&proj, 600.0, &photographed, &HashMap::new());
        assert_eq!(photo.sample_lat_lon(40.19, -5.53), Some([96, 96, 96]));
        let painted_tiles = [tile(true)];
        let painted = TerrainTileSampler::new(&proj, 600.0, &painted_tiles, &HashMap::new());
        assert_eq!(painted.sample_lat_lon(40.19, -5.53), None);
    }

    #[test]
    fn synthetic_photo_junction_never_splits_and_60m_patch_merges() {
        let proj = LocalProjection::new(40.19, -5.53).unwrap();
        let mut ways = vec![
            asphalt_way(&[[0.0, 0.0], [250.0, 0.0]], true),
            asphalt_way(&[[250.0, 0.0], [500.0, 0.0]], true),
            asphalt_way(&[[250.0, 0.0], [250.0, 60.0]], false),
        ];
        // Route is dark [85, 85, 85] except a 60 m bright patch [160, 160, 160] across x = 220..280
        // (straddling the junction at x = 250) and the short 60 m side branch.
        let sampler = FnSampler(|lat, lon| {
            let [x, z] = proj.project(lat, lon);
            if z > 4.0 || (220.0..=280.0).contains(&x) {
                Some([160, 160, 160])
            } else {
                Some([85, 85, 85])
            }
        });
        measure_asphalt_tones_from_sampler(&mut ways, &proj, &sampler);
        for w in &ways {
            assert_eq!(w.material, MeshMaterial::AsphaltTone(0));
        }
    }
}
