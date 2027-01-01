// SPDX-License-Identifier: AGPL-3.0-or-later

//! Headless check of the horizon: the landscape rings painted from the driver's eye on a
//! synthetic relief, without the game and without any real map data.
//!
//! The distant landscape is the part of a stage nobody can judge from numbers alone: whether the
//! far ring reads as mountains or as a blurred skirt, whether the ridges keep their silhouette,
//! and whether the sky shows through where the middle ring and the horizon meet. This module
//! builds a made-up relief (hills over the stage box, a few ridges several kilometres out),
//! generates the same rings a build does, and paints one panorama per heading with the software
//! renderer of [`crate::render`], so a before and an after can be compared picture by picture.
//!
//! Nothing here reaches a track: it is a measuring tool, like `audit` or `render`.

use std::collections::BTreeSet;
use std::path::{Path, PathBuf};
use std::time::Instant;

use terracorsa_road_solver::square::Squared;

use terracorsa_ac_formats::TerrainTileTexture;
use terracorsa_core_geo::{ElevationGrid, LocalProjection};
use terracorsa_road_solver::{MeshData, TerrainSampler};

use crate::engine::landscape::{generate_rings_with_water_and_seam, landscape_chunks, LandscapeTerrain};
use crate::haze::HazeGradient;
use crate::preview::encode_preview_scenes;
use crate::render::{render_views, sky_mask, RenderCamera, RenderInput};

/// Side of the synthetic stage box (m). Small, so the check stays quick, but wide enough for a
/// whole stage's worth of middle ring around the camera.
pub const CHECK_BOX_M: f64 = 3_200.0;
/// Side of one cell of the middle ring (m): the check runs on the same tile grid a build uses.
pub const CHECK_CELL_M: f64 = 400.0;
/// Distance from the box to the edge of the far ring (m) when the caller asks for no other.
pub const CHECK_HORIZON_M: f64 = 12_000.0;
/// Height of the eye above the ground (m): the driver's seat.
pub const DRIVER_EYE_M: f64 = 1.1;
/// Step of the fine synthetic relief inside the box (m).
const CHECK_FINE_STEP_M: f64 = 20.0;
/// Step of the synthetic relief outside the box (m): fine enough that the coarse far mesh has
/// real ridges to keep, and cheap enough to sample a grid tens of kilometres wide.
const CHECK_OUTER_STEP_M: f64 = 40.0;

/// What the check paints.
#[derive(Debug, Clone)]
pub struct HorizonCheck {
    /// Folder for the PNGs.
    pub shots: PathBuf,
    pub width: usize,
    pub height: usize,
    /// Distance from the box to the edge of the far ring (m).
    pub horizon_m: f64,
    /// One panorama per heading, in compass degrees.
    pub headings: Vec<f64>,
    /// Vertical field of view of each panorama (degrees).
    pub fov_deg: f64,
    /// Longest side of the made-up photos (px): the mesh is the same whatever this says, so a
    /// quick check can shrink them.
    pub photo_side_max: u32,
}

impl HorizonCheck {
    pub fn new(shots: impl Into<PathBuf>) -> Self {
        Self {
            shots: shots.into(),
            width: 1_280,
            height: 720,
            horizon_m: CHECK_HORIZON_M,
            headings: vec![0.0, 90.0, 180.0, 270.0],
            fov_deg: 62.0,
            photo_side_max: 1_024,
        }
    }
}

/// Numbers of the check: what the rings cost and how much of the picture was sky.
#[derive(Debug, Clone, Default)]
pub struct HorizonReport {
    pub mid_tiles: usize,
    pub mid_triangles: usize,
    pub far_tiles: usize,
    pub far_triangles: usize,
    /// Distance from the projection origin to the farthest corner of the far ring (km).
    pub far_reach_km: f64,
    /// Bytes of far-ring photo before it is compressed to DDS.
    pub far_photo_bytes: usize,
    /// Pixels that saw no ground at all from straight above the line where the two rings meet:
    /// a crack or a hole there, and nothing else.
    pub seam_sky_pixels: usize,
    /// Milliseconds spent on the rings, on the made-up photos and on painting.
    pub plan_ms: u64,
    pub photo_ms: u64,
    pub paint_ms: u64,
    /// Peak memory of the process so far (MB), for the build budget.
    pub peak_ram_mb: f64,
    /// One per heading.
    pub views: Vec<HorizonView>,
}

/// One painted panorama.
#[derive(Debug, Clone)]
pub struct HorizonView {
    pub name: String,
    pub heading_deg: f64,
    pub path: PathBuf,
    /// Pixels with no mesh: the sky over the horizon.
    pub sky_pixels: usize,
    /// Sky pixels below the level of the eye. A downward ray always meets ground, so these are
    /// the gaps: a hole between the rings, a crack in the terrain or the void under its edge.
    pub sky_below_eye: usize,
}

/// Paint the check and return what it measured.
pub fn run(check: &HorizonCheck) -> Result<HorizonReport, String> {
    let started = Instant::now();
    let (main, outer, box_rect, corridor, proj) = synthetic_relief(check.horizon_m);
    let terrain = LandscapeTerrain::new(&main, Some(&outer));
    let landscape = generate_rings_with_water_and_seam(
        box_rect,
        &corridor,
        CHECK_CELL_M,
        &terrain,
        true,
        check.horizon_m,
        &proj,
        None,
        None,
    );
    let plan_ms = started.elapsed().as_millis() as u64;
    let photos_started = Instant::now();
    let triangles =
        |meshes: &[MeshData]| -> usize { meshes.iter().map(|mesh| mesh.indices.len() / 3).sum() };
    let mid_triangles = triangles(&landscape.mid_meshes);
    let far_triangles = triangles(&landscape.far_meshes);
    let mid_tiles = landscape.mid_meshes.len();
    let far_tiles = landscape.far_meshes.len();
    let far_reach_km = landscape
        .plan
        .outer_rect
        .iter()
        .map(|v| v.abs())
        .fold(0.0_f64, f64::max)
        / 1_000.0;
    let far_key = terracorsa_road_solver::FAR_TILE_KEY_BASE;
    // El horizonte sale con la misma bruma cocida que en un build: sin ella el borde del mundo se
    // recorta contra el cielo y la comprobación estaría mirando otra cosa.
    let centre = [
        (landscape.plan.inner_rect[0] + landscape.plan.inner_rect[2]) * 0.5,
        (landscape.plan.inner_rect[1] + landscape.plan.inner_rect[3]) * 0.5,
    ];
    let haze = HazeGradient::for_ring(centre, landscape.plan.outer_distance_m);
    let photos = synthetic_photos(
        &landscape,
        &corridor,
        &terrain,
        check.photo_side_max,
        &haze,
    );
    let photo_ms = photos_started.elapsed().as_millis() as u64;
    let paint_started = Instant::now();

    let far_photo_bytes = photos
        .iter()
        .filter(|tile| tile.cell_x >= far_key)
        .map(|tile| tile.bytes.len())
        .sum();

    // The corridor cells are what the driver stands on: a build draws them from its own meshes,
    // and the check needs them for the eye height under the camera and for the ground of the
    // nearest metres. They ride in the same file as the middle ring.
    let ground: Vec<MeshData> = corridor
        .iter()
        .map(|&cell| {
            terracorsa_road_solver::emit_mid_tile(
                cell,
                CHECK_CELL_M,
                landscape.plan.mid_step_m,
                &terrain,
            )
        })
        .collect();
    let inner_rect = landscape.plan.inner_rect;
    let chunks = landscape_chunks(landscape, ground, &[]).map_err(|e| e.to_string())?;
    let mut scenes = Vec::new();
    for mut chunk in chunks {
        terracorsa_ac_formats::apply_terrain_tiles_to_scene(&mut chunk.scene, &photos, &[]);
        scenes.push((chunk.filename, chunk.scene));
    }
    let encoded = encode_preview_scenes(scenes.iter().map(|(name, scene)| (name.as_str(), scene)));

    let [spot_x, spot_z] = camera_spot();
    let (lat, lon) = proj.unproject(spot_x, spot_z);
    let cameras: Vec<RenderCamera> = check
        .headings
        .iter()
        .enumerate()
        .map(|(index, &heading)| RenderCamera {
            name: format!("horizonte-{index:02}"),
            lat,
            lon,
            height_m: DRIVER_EYE_M,
            heading_deg: heading,
            pitch_deg: 0.0,
            fov_deg: check.fov_deg,
        })
        .collect();
    let input = RenderInput {
        origin_lat: proj.origin_lat(),
        origin_lon: proj.origin_lon(),
        meshes: &encoded.meshes,
        materials: &encoded.materials,
        scene: &encoded.scene,
    };
    let painted = render_views(&input, &cameras, check.width, check.height, &check.shots, &[])?;
    let mut views = Vec::with_capacity(painted.len());
    for (view, camera) in painted.iter().zip(&cameras) {
        let mask = sky_mask(&input, camera, check.width, check.height)?;
        let eye_row = check.height / 2;
        let sky_below_eye = mask
            .iter()
            .enumerate()
            .filter(|(index, is_sky)| **is_sky && index / check.width > eye_row)
            .count();
        views.push(HorizonView {
            name: view.name.clone(),
            heading_deg: camera.heading_deg,
            path: view.path.clone(),
            sky_pixels: view.sky_pixels,
            sky_below_eye,
        });
    }
    let seam_sky_pixels = seam_holes(&input, &proj, inner_rect, &check.shots)?;
    let paint_ms = paint_started.elapsed().as_millis() as u64;
    Ok(HorizonReport {
        mid_tiles,
        mid_triangles,
        far_tiles,
        far_triangles,
        far_reach_km,
        far_photo_bytes,
        seam_sky_pixels,
        views,
        plan_ms,
        photo_ms,
        paint_ms,
        peak_ram_mb: crate::mem::current_process_memory().map_or(0.0, |memory| memory.hwm_mb()),
    })
}

/// Sky seen from straight above the line where the two rings meet: a crack between them, a hole
/// in the terrain or a skirt that does not close would show up here and nowhere else.
///
/// The cameras stand over the middle of each of the four sides of the box, high enough that the
/// whole frame lands on the ground.
fn seam_holes(
    input: &RenderInput<'_>,
    proj: &LocalProjection,
    inner_rect: [f64; 4],
    shots: &Path,
) -> Result<usize, String> {
    let middle_x = (inner_rect[0] + inner_rect[2]) * 0.5;
    let middle_z = (inner_rect[1] + inner_rect[3]) * 0.5;
    let side = 256;
    let mut holes = 0;
    for (index, (x, z)) in [
        (middle_x, inner_rect[1]),
        (middle_x, inner_rect[3]),
        (inner_rect[0], middle_z),
        (inner_rect[2], middle_z),
    ]
    .into_iter()
    .enumerate()
    {
        let (lat, lon) = proj.unproject(x, z);
        let camera = RenderCamera {
            name: format!("union-{index:02}"),
            lat,
            lon,
            height_m: 900.0,
            heading_deg: 0.0,
            pitch_deg: -89.9,
            fov_deg: 60.0,
        };
        let views = render_views(input, std::slice::from_ref(&camera), side, side, shots, &[])?;
        for view in views {
            holes += view.sky_pixels;
        }
    }
    Ok(holes)
}

/// Where the panorama stands, in metres of the projection: inside the box, off the corridor.
fn camera_spot() -> [f64; 2] {
    [CHECK_BOX_M * 0.45, CHECK_BOX_M * 0.55]
}

/// The made-up relief of the check: gentle hills over the stage box and a handful of ridges out
/// in the far ring, all on neutral coordinates around the projection origin.
fn synthetic_relief(
    horizon_m: f64,
) -> (
    ElevationGrid,
    ElevationGrid,
    [f64; 4],
    BTreeSet<(i32, i32)>,
    LocalProjection,
) {
    let proj = LocalProjection::new(0.0, 0.0).expect("origin projection");
    let box_rect = [0.0, 0.0, CHECK_BOX_M, CHECK_BOX_M];
    // A corridor of cells across the box, so the middle ring only covers the rest of it, like a
    // real stage's.
    let cells = (CHECK_BOX_M / CHECK_CELL_M).round() as i32;
    let corridor: BTreeSet<(i32, i32)> = (0..cells)
        .flat_map(|cz| (0..cells).map(move |cx| (cx, cz)))
        .filter(|(cx, cz)| (cx + cz) % 7 <= 1)
        .collect();

    let margin = 400.0;
    let fine = grid_over(
        [
            box_rect[0] - margin,
            box_rect[1] - margin,
            box_rect[2] + margin,
            box_rect[3] + margin,
        ],
        CHECK_FINE_STEP_M,
        &relief,
    );
    let reach = horizon_m + margin;
    let outer = grid_over(
        [
            box_rect[0] - reach,
            box_rect[1] - reach,
            box_rect[2] + reach,
            box_rect[3] + reach,
        ],
        CHECK_OUTER_STEP_M,
        &relief,
    );
    (fine, outer, box_rect, corridor, proj)
}

/// A grid sampling `f` over `rect`, one row and column past its far edges so the whole rectangle
/// is covered.
fn grid_over(rect: [f64; 4], step: f64, f: &dyn Fn(f64, f64) -> f64) -> ElevationGrid {
    let cols = (((rect[2] - rect[0]) / step).ceil() as usize).max(2) + 1;
    let rows = (((rect[3] - rect[1]) / step).ceil() as usize).max(2) + 1;
    ElevationGrid::from_fn(cols, rows, rect[0], rect[1], step, step, |x, z| {
        f(x, z) as f32
    })
    .expect("synthetic relief")
}

/// Relief of the check, in metres: a valley over the stage box and mountains that carry a
/// silhouette around it.
///
/// The crests are narrow and tall on purpose: a mesh that samples the ground too rarely rounds
/// them off, which is exactly what the check has to show.
fn relief(x: f64, z: f64) -> f64 {
    let centre = CHECK_BOX_M * 0.5;
    let radius = ((x - centre).squared() + (z - centre).squared()).sqrt();
    let valley = 130.0 + 8.0 * (x / 220.0).sin() + 6.0 * (z / 260.0).cos();
    let mut mountains = 260.0;
    // Ridged relief: sharp crests along rotated axes, of two or three scales.
    for (angle, wavelength, amplitude) in [
        (0.31_f64, 2_600.0_f64, 620.0_f64),
        (1.12, 1_700.0, 420.0),
        (2.44, 1_050.0, 240.0),
        (0.87, 620.0, 110.0),
    ] {
        let a = (x * angle.cos() + z * angle.sin()) / wavelength;
        let b = (-x * angle.sin() + z * angle.cos()) / (wavelength * 1.7);
        let crest = 1.0 - (a.sin() * b.cos()).abs();
        mountains += amplitude * crest.squared();
    }
    // The valley floor reaches out of the box and hands over to the mountains.
    let t = smoothstep(((radius - 900.0) / 2_200.0).clamp(0.0, 1.0));
    valley + (mountains - valley) * t
}

/// Hermite ease of `t` in `0..=1`.
fn smoothstep(t: f64) -> f64 {
    t * t * (3.0 - 2.0 * t)
}

/// One made-up aerial photo per landscape tile, coloured from the relief: grass on the flats,
/// rock on the steep faces and a pale band high up. The check is not about the aerial photograph,
/// but a flat colour would hide a mesh too coarse to carry the ridges.
fn synthetic_photos(
    landscape: &crate::engine::landscape::Landscape,
    corridor: &BTreeSet<(i32, i32)>,
    terrain: &LandscapeTerrain<'_>,
    side_max: u32,
    haze: &HazeGradient,
) -> Vec<TerrainTileTexture> {
    let mut wanted: Vec<((i32, i32), [f64; 4], u32)> = landscape
        .photo_plans
        .iter()
        .map(|plan| {
            (
                (plan.cell_x, plan.cell_z),
                plan.local_rect,
                plan.texture_side.clamp(16, side_max.max(16)),
            )
        })
        .collect();
    for &cell in corridor {
        let rect = [
            f64::from(cell.0) * CHECK_CELL_M,
            f64::from(cell.1) * CHECK_CELL_M,
            f64::from(cell.0 + 1) * CHECK_CELL_M,
            f64::from(cell.1 + 1) * CHECK_CELL_M,
        ];
        wanted.push((cell, rect, 256.min(side_max.max(16))));
    }
    let mut tiles = Vec::with_capacity(wanted.len());
    for ((cell_x, cell_z), rect, side) in wanted {
        let material = terracorsa_ac_formats::terrain_tile_material_name(
            cell_x,
            cell_z,
            terracorsa_ac_formats::TerrainTileSlot::WHOLE_CELL,
        );
        let mut pixels = Vec::with_capacity((side * side * 4) as usize);
        for py in 0..side {
            let z = rect[1] + (rect[3] - rect[1]) * (f64::from(py) + 0.5) / f64::from(side);
            for px in 0..side {
                let x = rect[0] + (rect[2] - rect[0]) * (f64::from(px) + 0.5) / f64::from(side);
                let height = terrain.sample_height(x, z);
                let slope = (((terrain.sample_height(x + 40.0, z)
                    - terrain.sample_height(x - 40.0, z))
                    / 80.0)
                    .squared()
                    + ((terrain.sample_height(x, z + 40.0) - terrain.sample_height(x, z - 40.0))
                        / 80.0)
                        .squared())
                .sqrt()
                .min(1.0);
                let grain = 0.85 + 0.3 * hash01(px, py);
                let grass = [86.0_f32, 104.0, 58.0];
                let rock = [122.0, 112.0, 102.0];
                let snow = [226.0, 228.0, 232.0];
                let high = ((height as f32 - 900.0) / 400.0).clamp(0.0, 1.0);
                let mut colour = [0_u8; 4];
                for channel in 0..3 {
                    let ground =
                        grass[channel] + (rock[channel] - grass[channel]) * slope as f32;
                    colour[channel] =
                        ((ground + (snow[channel] - ground) * high) * grain) as u8;
                }
                colour[3] = 255;
                pixels.extend_from_slice(&colour);
            }
        }
        let Some(bytes) = encode_png(side, side, &pixels) else {
            continue;
        };
        let bytes = if cell_x >= terracorsa_road_solver::FAR_TILE_KEY_BASE {
            haze.bake(&bytes, rect).unwrap_or(bytes)
        } else {
            bytes
        };
        tiles.push(TerrainTileTexture {
            cell_x,
            cell_z,
            slot: terracorsa_ac_formats::TerrainTileSlot::WHOLE_CELL,
            material: material.clone(),
            texture_name: format!("{material}.png"),
            tile_size_m: (rect[2] - rect[0]) as f32,
            bytes,
            plain: true,
            synthetic: false,
        });
    }
    tiles
}

/// PNG of an RGBA8 buffer: what the photos of the rings travel in before the writer compresses
/// them, and what the preview and the check renderer can decode.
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

/// Deterministic noise in `0..1` from a pixel's coordinates: the check has to paint the same
/// picture on every machine.
fn hash01(x: u32, y: u32) -> f32 {
    let mut h = x.wrapping_mul(37_219) ^ y.wrapping_mul(91_819);
    h ^= h >> 13;
    h = h.wrapping_mul(1_274_126_177);
    ((h ^ (h >> 16)) & 0xffff) as f32 / 65_535.0
}
