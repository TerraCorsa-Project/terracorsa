// Copyright (C) 2026 TerraCorsa Contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

//! Multi-simulator exporter architecture (`SimExporter`), intermediate
//! [`TrackPackageInput`], [`AssettoCorsaExporter`], and [`AcRallyExporterStub`].

use std::collections::{HashMap, HashSet};
use std::fs;
use std::hash::{Hash, Hasher};
use std::path::{Path, PathBuf};
use std::sync::{Mutex, OnceLock};

use rayon::prelude::*;
use serde::{Deserialize, Serialize};

use crate::ai::{write_ai_file, AiSplinePoint};
use crate::cleanup;
use crate::configs::{
    auto_cameras_from_points, generate_cameras_ini, generate_ext_config_ini,
    generate_lighting_ini, generate_map_ini, generate_models_ini, generate_readme_track,
    generate_surfaces_ini_for, generate_ui_track_json_with_pitboxes, render_map_png,
    render_outline_png, render_preview_png, render_preview_png_on_photo, MapProjection, ModelEntry, StreetLightInput,
    TrackCamera,
};
use crate::csp_live::{
    generate_cell_manifest_json, generate_csp_live_lua, CspLiveCell, CspLiveConfig,
};
use crate::kn5::{
    generate_default_textures, generate_tinted_procedural_png, write_kn5_file, Kn5Material,
    Kn5Mesh, Kn5Node, Kn5Scene, Kn5Texture, ProceduralTextureKind, ShaderProperty,
    TextureMapping, Transform4x4,
};
use crate::photo_textures::{
    apply_photo_textures, asphalt_tone_texture_name, decode_image, encode_png,
    parse_asphalt_tone_material, resize_to_budget, tint_asphalt_rgb,
    PhotoTextureInput, ASPHALT_TONE_TEXTURE_SIZE, ASPHALT_TONE_TINTS,
};
use crate::textures::ASPHALT_TILE_M;
use crate::{AcFormatsError, Result};

static EXPORTER_DEFAULT_TEXTURES: OnceLock<Vec<Kn5Texture>> = OnceLock::new();

/// Returns the cached default procedural `.kn5` texture set (`OnceLock`-backed)
/// so track exporters never re-synthesize or re-encode fallback PNGs across chunks.
pub fn cached_default_textures() -> Result<Vec<Kn5Texture>> {
    if let Some(cached) = EXPORTER_DEFAULT_TEXTURES.get() {
        return Ok(cached.clone());
    }
    let textures = generate_default_textures()?;
    let _ = EXPORTER_DEFAULT_TEXTURES.set(textures.clone());
    Ok(textures)
}

/// Number of grid slots that fits each track kind when the request does not ask for one.
fn default_grid_slots(kind: TrackKind) -> usize {
    match kind {
        TrackKind::Circuit => 12,
        TrackKind::RallyStage => 2,
        TrackKind::FreeRoam => 16,
    }
}

/// Resolves the final grid and pit spawns for `input` once before preparing individual chunks.
pub fn resolve_track_spawns(input: &TrackPackageInput) -> TrackSpawns {
    let target_slots = input
        .grid_slots
        .map(|n| n.clamp(1, 64))
        .unwrap_or_else(|| default_grid_slots(input.track_kind));
    resolve_grid_and_pit_spawns(&input.spawns, &input.fast_lane, target_slots)
}

/// Prepares every chunk of `input` into the exact scene the `.kn5` writer serializes.
///
/// This is the single place a chunk becomes a game scene: the default texture table when the
/// chunk has none, the CC0 photographs, the orthophoto bound to the terrain material, the
/// `AC_*` dummies in the first chunk and the final [`Kn5Scene::prune_unused`]. The exporter and
/// the 3D preview of the desktop app both call it, so the preview draws what the game loads
/// instead of a second, hand-kept reconstruction.
pub fn prepare_kn5_scenes(input: &TrackPackageInput) -> Result<Vec<Kn5Scene>> {
    let spawns = resolve_track_spawns(input);
    prepare_kn5_scenes_with_spawns(input, &spawns)
}

fn prepare_kn5_scenes_with_spawns(
    input: &TrackPackageInput,
    spawns: &TrackSpawns,
) -> Result<Vec<Kn5Scene>> {
    input
        .kn5_chunks
        .iter()
        .enumerate()
        .map(|(idx, chunk)| {
            prepare_single_kn5_scene_consuming(input, idx, chunk.scene.clone(), spawns, false)
        })
        .collect()
}

/// Prepares one [`Kn5Scene`] by moving it in without cloning.
///
/// `_for_preview` marks a scene headed for the in-app preview instead of a `.kn5` on disk. The
/// terrain is dressed the same either way: the mask and the four detail layers go in for the
/// preview too, so the viewer and the check render show the ground the game draws.
pub fn prepare_single_kn5_scene_consuming(
    input: &TrackPackageInput,
    idx: usize,
    scene: Kn5Scene,
    spawns: &TrackSpawns,
    for_preview: bool,
) -> Result<Kn5Scene> {
    prepare_scene(
        input,
        TilePhotos::Borrowed(&input.terrain_tiles),
        idx,
        scene,
        spawns,
        for_preview,
    )
}

/// Prepares one [`Kn5Scene`] for a build that owns the staged photos.
///
/// A photo no later file binds is moved out of `tiles` into the scene instead of copied, so the
/// build never holds the aerial photos twice: on a five kilometre stage that copy was the largest
/// thing the export allocated besides the meshes, and it grows with the length of the stage.
pub fn prepare_single_kn5_scene_taking(
    input: &TrackPackageInput,
    tiles: &mut Vec<TerrainTileTexture>,
    movable: &HashSet<TerrainTileKey>,
    idx: usize,
    scene: Kn5Scene,
    spawns: &TrackSpawns,
) -> Result<Kn5Scene> {
    prepare_scene(
        input,
        TilePhotos::Owned { tiles, movable },
        idx,
        scene,
        spawns,
        false,
    )
}

fn prepare_scene(
    input: &TrackPackageInput,
    photos: TilePhotos<'_>,
    idx: usize,
    mut scene: Kn5Scene,
    spawns: &TrackSpawns,
    _for_preview: bool,
) -> Result<Kn5Scene> {
    let has_terrain_mat = scene.materials.iter().any(|mat| {
        mat.name.eq_ignore_ascii_case("mat_grass") || mat.name.eq_ignore_ascii_case("terrain")
    });
    let has_tiles = !photos.is_empty();
    let ortho_to_apply = input
        .terrain_ortho_texture
        .as_ref()
        .filter(|(name, bytes)| {
            !name.is_empty()
                && !bytes.is_empty()
                && !has_tiles
                && (idx == 0 || has_terrain_mat)
        });
    // Prune unused materials first so a chunk that only paints grass does not drag the other
    // sixteen default PNGs into memory, then attach only the default textures still bound so
    // `apply_tree_atlas` and `apply_photo_textures` can replace them in place.
    if !scene.materials.is_empty() {
        scene.prune_unused()?;
        attach_missing_default_textures(&mut scene, input.tree_atlas_png.is_some())?;
    }
    if let Some(tree_atlas) = &input.tree_atlas_png {
        crate::tree_atlas::apply_tree_atlas(&mut scene, tree_atlas);
    }
    if let Some(sign_atlas) = &input.sign_atlas_png {
        crate::kn5::apply_sign_atlas(&mut scene, sign_atlas);
    }
    if !input.photo_textures.is_empty() {
        apply_photo_textures(&mut scene, &input.photo_textures)?;
    }
    apply_asphalt_tones(&mut scene, &input.photo_textures)?;
    if let Some((tex_name, bytes)) = ortho_to_apply {
        apply_terrain_ortho_to_scene(&mut scene, tex_name, bytes);
    }
    if has_tiles {
        // The tile photo, its mask and the four detail layers go in whatever the scene is for:
        // the check render and the 3D viewer show the ground the game draws, grain included, and
        // a preview that showed a flat photo would be checking a terrain nobody drives on.
        let ground = crate::ground_dress::Ground::new(&input.fast_lane, input.origin_lat);
        apply_terrain_tiles_to_scene_with_mode(
            &mut scene,
            photos,
            &input.photo_textures,
            false,
            Some(&ground),
        );
        crate::ground_dress::split_steep_faces(&mut scene, &input.photo_textures)?;
    }
    if idx == 0 {
        inject_spawns_into_scene(&mut scene, spawns);
    }
    scene.prune_unused()?;
    Ok(scene)
}

/// Attaches the default procedural textures the scene binds and does not carry yet, in canonical
/// order so `.kn5` output stays byte-deterministic.
///
/// `tree_atlas_from_photo` says a photographic atlas is about to replace `tree_atlas.png`. That one
/// is a 4096 px drawing, several times the cost of the rest of the set together, and a build that
/// carries the photo never writes it: its slot goes in empty and the photo fills it right after
/// (a slot no material binds is dropped by the final [`Kn5Scene::prune_unused`] anyway).
fn attach_missing_default_textures(scene: &mut Kn5Scene, tree_atlas_from_photo: bool) -> Result<()> {
    if scene.materials.is_empty() {
        return Ok(());
    }
    let mut needed: HashSet<&str> = HashSet::new();
    for mat in &scene.materials {
        for mapping in &mat.texture_mappings {
            if !mapping.texture_name.is_empty() {
                needed.insert(mapping.texture_name.as_str());
            }
        }
    }
    let existing: HashSet<String> = scene.textures.iter().map(|t| t.name.clone()).collect();
    let missing: HashSet<String> = needed
        .into_iter()
        .filter(|name| !existing.contains(*name))
        .map(str::to_string)
        .collect();
    if missing.is_empty() {
        return Ok(());
    }
    let names: Vec<&str> = ProceduralTextureKind::ALL
        .iter()
        .map(|kind| kind.default_filename())
        .filter(|name| missing.contains(*name))
        .collect();
    let atlas_from_photo =
        tree_atlas_from_photo && names.contains(&crate::tree_atlas::TREE_ATLAS_TEXTURE);
    let draw: Vec<&str> = names
        .iter()
        .copied()
        .filter(|name| !(atlas_from_photo && *name == crate::tree_atlas::TREE_ATLAS_TEXTURE))
        .collect();
    let mut drawn: HashMap<String, Kn5Texture> = crate::kn5::default_textures_named(&draw)?
        .into_iter()
        .map(|texture| (texture.name.clone(), texture))
        .collect();
    for name in names {
        match drawn.remove(name) {
            Some(texture) => scene.textures.push(texture),
            None if atlas_from_photo && name == crate::tree_atlas::TREE_ATLAS_TEXTURE => {
                scene.textures.push(Kn5Texture::new(name, Vec::new()));
            }
            None => {
                return Err(AcFormatsError::InvalidInput(format!(
                    "default texture '{name}' was not drawn"
                )))
            }
        }
    }
    Ok(())
}

/// Target racing simulator backend.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum SimulatorTarget {
    /// Assetto Corsa (2014) + Custom Shaders Patch.
    AssettoCorsa,
    /// Assetto Corsa Rally (future exporter scaffold).
    AssettoCorsaRally,
}

/// High-level track discipline / layout type.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum TrackKind {
    Circuit,
    RallyStage,
    FreeRoam,
}

/// Geospatial source whose license requires a notice in the exported track's `ATTRIBUTION.txt`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum AttributionSource {
    /// OpenStreetMap vector map data (roads, buildings, land cover).
    OpenStreetMap,
    /// OpenStreetMap vector map data served from a Geofabrik extract (`download.geofabrik.de`).
    OpenStreetMapGeofabrik,
    /// IGN España MDT digital terrain model.
    IgnMdt,
    /// IGN España PNOA orthophoto.
    Pnoa,
    /// IGN España official road network (IGR Redes de Transporte, INSPIRE `tn-ro:RoadLink`).
    IgnRoadLinks,
    /// Dirección General del Catastro building footprints.
    Catastro,
    /// AWS Terrain Tiles (Mapzen Terrarium) global elevation.
    TerrainTiles,
    /// IGN France RGE ALTI® digital terrain model.
    IgnFranceRgeAlti,
    /// Swisstopo swissALTI3D digital terrain model.
    Swisstopo,
    /// CC0 photo textures from ambientCG (no attribution required, courtesy line).
    AmbientCg,
    /// CC0 photo textures from Poly Haven (no attribution required, courtesy line).
    PolyHaven,
    /// Official sign typeface, distributed under the SIL Open Font License 1.1.
    SignFont,
    /// Official Spanish road sign SVGs from Wikimedia Commons (public domain).
    WikimediaCommonsSigns,
}

impl AttributionSource {
    /// Exact notice line required by the source's license.
    pub const fn notice(self) -> &'static str {
        match self {
            Self::OpenStreetMap => "Map data © OpenStreetMap contributors, available under the Open Database License (ODbL) 1.0 — https://www.openstreetmap.org/copyright",
            Self::OpenStreetMapGeofabrik => "Map data © OpenStreetMap contributors, available under the Open Database License (ODbL) 1.0 — extract by Geofabrik GmbH (download.geofabrik.de) — https://www.openstreetmap.org/copyright",
            Self::IgnMdt => "Elevation: MDT © Instituto Geográfico Nacional de España (CC BY 4.0) — https://www.ign.es",
            Self::Pnoa => "Orthophoto: PNOA cedido por © Instituto Geográfico Nacional de España (CC BY 4.0) — https://pnoa.ign.es",
            Self::IgnRoadLinks => "Road data: IGR Redes de Transporte (INSPIRE) © Instituto Geográfico Nacional de España / CNIG, CC BY 4.0 scne.es — https://servicios.idee.es/wfs-inspire/transportes",
            Self::Catastro => "Buildings: © Dirección General del Catastro — https://www.catastro.hacienda.gob.es",
            Self::TerrainTiles => "Elevation: Terrain Tiles (Mapzen / AWS Open Data), derived from SRTM (NASA/USGS), GMTED2010, ETOPO1, NED/3DEP (USGS), EU-DEM (Copernicus) and other sources — https://github.com/tilezen/joerd/blob/master/docs/attribution.md",
            Self::IgnFranceRgeAlti => "Elevation: RGE ALTI® © IGN France (Licence Ouverte / Etalab 2.0) — https://geoservices.ign.fr",
            Self::Swisstopo => "Elevation: swissALTI3D © Federal Office of Topography swisstopo — https://www.swisstopo.admin.ch",
            Self::AmbientCg => "Some surface and vegetation textures: ambientCG — https://ambientcg.com (CC0 1.0, no attribution required; credited with thanks)",
            Self::PolyHaven => "Some surface and vegetation textures: Poly Haven — https://polyhaven.com (CC0 1.0, no attribution required; credited with thanks)",
            Self::SignFont => "Sign typeface: Carretera Convencional (CCRIGE) — SIL Open Font License 1.1 — https://github.com/swaree/CCRIGE",
            Self::WikimediaCommonsSigns => "Traffic sign drawings: Catálogo oficial de señales de tráfico de España via Wikimedia Commons — https://commons.wikimedia.org/wiki/Category:SVG_road_signs_in_Spain (Public domain, no attribution required; credited with thanks)",
        }
    }
}

/// Declarative provider licence & attribution record from `providers/<country>/<provider>.toml`.
#[derive(Debug, Clone, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub struct ProviderAttributionNotice {
    pub id: String,
    pub kind_label: String,
    pub provider_name: String,
    pub attribution: String,
    pub licence_id: String,
    pub licence_url: String,
    pub source_url: String,
    pub checked: String,
    pub redistributable: bool,
    pub commercial: bool,
    pub share_alike: bool,
}

/// Renders `ATTRIBUTION.txt`: the TerraCorsa line plus one notice per source actually used,
/// deduplicated and in the order they were first supplied.
pub fn generate_attribution_txt(sources: &[AttributionSource]) -> String {
    generate_attribution_txt_with_providers(sources, &[])
}

/// Renders `ATTRIBUTION.txt` combining built-in [`AttributionSource`] entries with declarative
/// [`ProviderAttributionNotice`] records from the provider manifests actually used.
pub fn generate_attribution_txt_with_providers(
    sources: &[AttributionSource],
    providers: &[ProviderAttributionNotice],
) -> String {
    let mut out = String::from("Generated with TerraCorsa (AGPL-3.0-or-later)\n");
    let mut written: Vec<AttributionSource> = Vec::with_capacity(sources.len());
    for &source in sources {
        if written.contains(&source) {
            continue;
        }
        written.push(source);
        out.push_str(source.notice());
        out.push('\n');
    }

    let mut seen_providers: Vec<(&str, &str)> = Vec::with_capacity(providers.len());
    for provider in providers {
        let key = (provider.id.as_str(), provider.kind_label.as_str());
        if seen_providers.contains(&key) {
            continue;
        }
        seen_providers.push(key);
        out.push_str(&format!(
            "{}: {}\n",
            provider.kind_label, provider.provider_name
        ));
        out.push_str(&format!("  {}\n", provider.attribution));
        out.push_str(&format!(
            "  {} — {}\n",
            provider.licence_id, provider.licence_url
        ));
        out.push_str(&format!(
            "  Source: {} (checked {}; modified: cropped and resampled)\n",
            provider.source_url, provider.checked
        ));
        if provider.share_alike {
            out.push_str(&format!(
                "  Share-alike: derived layer must be shared under {}\n",
                provider.licence_id
            ));
        }
        if !provider.redistributable {
            out.push_str("  Non-redistributable: local use only\n");
        }
    }
    out
}

/// Spawn or timing-gate transform in Assetto Corsa local space (`+Y` up, `+Z` forward).
#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct SpawnTransform {
    pub position: [f32; 3],
    pub forward: [f32; 3],
}

impl SpawnTransform {
    pub const fn new(position: [f32; 3], forward: [f32; 3]) -> Self {
        Self { position, forward }
    }

    /// Converts to a `.kn5` 4x4 transform matrix.
    pub fn to_kn5_transform(self) -> Transform4x4 {
        Transform4x4::from_position_and_forward(self.position, self.forward)
    }
}

/// Collection of AC dummy spawn & timing gate transforms.
#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct TrackSpawns {
    /// Grid starting slots (`AC_START_0..11`).
    pub starts: Vec<SpawnTransform>,
    /// Pit box slots (`AC_PIT_0..7`).
    pub pits: Vec<SpawnTransform>,
    /// Hotlap starting slot (`AC_HOTLAP_START_0`).
    pub hotlap_start: Option<SpawnTransform>,
    /// Point-to-point A2B start gate (`AC_AB_START_L`, `AC_AB_START_R`).
    pub ab_start: Option<(SpawnTransform, SpawnTransform)>,
    /// Point-to-point A2B finish gate (`AC_AB_FINISH_L`, `AC_AB_FINISH_R`).
    pub ab_finish: Option<(SpawnTransform, SpawnTransform)>,
    /// Sector/lap timing gates (`AC_TIME_0_L`, `AC_TIME_0_R`, ...).
    pub timing_gates: Vec<(SpawnTransform, SpawnTransform)>,
}

/// One terrain tile's own aerial photo for the `.kn5`.
///
/// The bytes stay PNG/JPEG in the scene so the preview can serve them to the browser; the writer
/// compresses them to DDS with mipmaps and one material per tile.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct TerrainTileTexture {
    pub cell_x: i32,
    pub cell_z: i32,
    /// Which photo tile of the cell this is: the whole cell, or one of the slots a cell next to
    /// the route is cut into so its photo can be sharper without a bigger texture.
    #[serde(default)]
    pub slot: TerrainTileSlot,
    /// `.kn5` material name (`terrain_r3c4`).
    pub material: String,
    /// Texture name before the writer turns it into `.dds` (`terrain_r3c4.png`).
    pub texture_name: String,
    /// Side of the tile in meters; the detail layers repeat relative to it.
    pub tile_size_m: f32,
    /// Raw JPEG or PNG bytes aligned to that tile's exact geographic box.
    pub bytes: Vec<u8>,
    /// Distant ground: the photo alone on a plain material, without the mask and the four
    /// detail layers that only pay off next to the car.
    #[serde(default)]
    pub plain: bool,
    /// Painted from the land cover and the relief of the stage instead of downloaded, because no
    /// orthophoto covers the box. It is bound and drawn like a photo, but it is not one: what the
    /// build reads off a photo (where the woods are, what tone the tarmac is) may not look at it.
    #[serde(default)]
    pub synthetic: bool,
}

/// Position of one terrain photo tile inside its cell.
///
/// A cell is normally covered by a single photo (`split` 1). Cells next to the route are cut into
/// `split × split` slots, one mesh and one photo each, because a 600 m tile would need a 4096 px
/// texture to reach the same metres per texel and four 2048 px ones cost the same memory while
/// letting each slot ask the photo at its own resolution.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize, Deserialize)]
pub struct TerrainTileSlot {
    /// Slots per axis inside the cell; 1 is the whole cell.
    pub split: u8,
    /// Column of the slot inside the cell, 0 is the west edge.
    pub sub_x: u8,
    /// Row of the slot inside the cell, 0 is the north edge.
    pub sub_y: u8,
}

impl Default for TerrainTileSlot {
    fn default() -> Self {
        Self::WHOLE_CELL
    }
}

impl TerrainTileSlot {
    /// The whole cell as one photo tile.
    pub const WHOLE_CELL: Self = Self {
        split: 1,
        sub_x: 0,
        sub_y: 0,
    };

    /// How many slots the cell is cut into per axis, never zero.
    pub fn split_count(&self) -> u8 {
        self.split.max(1)
    }

    /// `true` when this slot is the whole cell.
    pub fn is_whole_cell(&self) -> bool {
        self.split_count() <= 1
    }

    /// Suffix the name of a tile of this slot carries after the cell (`_s1_0`), empty for a whole
    /// cell. It keeps every name parseable back to the slot it came from.
    pub fn name_suffix(&self) -> String {
        if self.is_whole_cell() {
            String::new()
        } else {
            format!("_s{}_{}", self.sub_x, self.sub_y)
        }
    }

    /// Metric rectangle `[x0, z0, x1, z1]` of this slot inside a cell of `cell_size_m` metres
    /// anchored at `(cell_x, cell_z)`.
    pub fn local_rect(&self, cell_x: i32, cell_z: i32, cell_size_m: f64) -> [f64; 4] {
        let split = f64::from(self.split_count());
        let slot = cell_size_m.max(1.0) / split;
        let x0 = f64::from(cell_x) * cell_size_m + f64::from(self.sub_x) * slot;
        let z0 = f64::from(cell_z) * cell_size_m + f64::from(self.sub_y) * slot;
        [x0, z0, x0 + slot, z0 + slot]
    }

    /// The photo tile this slot is, as a mesh name names it.
    pub fn key(&self, cell_x: i32, cell_z: i32) -> TerrainTileKey {
        (
            cell_x,
            cell_z,
            (!self.is_whole_cell()).then_some((self.sub_x, self.sub_y)),
        )
    }
}

/// What [`apply_terrain_tiles_to_scene`] bound.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct TerrainTileReport {
    /// Tiles whose material and texture this scene actually uses.
    pub tiles_bound: usize,
}

/// `.kn5` material name of a terrain tile.
pub fn terrain_tile_material_name(cell_x: i32, cell_z: i32, slot: TerrainTileSlot) -> String {
    fn axis(value: i32) -> String {
        if value < 0 {
            format!("m{}", value.unsigned_abs())
        } else {
            value.to_string()
        }
    }
    format!(
        "terrain_r{}c{}{}",
        axis(cell_x),
        axis(cell_z),
        slot.name_suffix()
    )
}

/// Reads the terrain photo tile a grass mesh belongs to from its name.
///
/// `1GRASS_tile_3_4` is a cell covered by one photo, and its slot is `None`;
/// `1GRASS_tile_3_4_s1_0` is one of the slots a cell next to the route is cut into. A grass verge
/// split by the mesh generator carries the `__tile_x_z` suffix and belongs to the whole cell.
/// Anything else (road shoulders, embankments) returns `None` and keeps its original `mat_grass`.
pub fn terrain_tile_from_mesh_name(name: &str) -> Option<TerrainTileKey> {
    fn parse_pair(text: &str) -> Option<(i32, i32)> {
        let mut parts = text.split('_');
        let x = parts.next()?.parse().ok()?;
        let z = parts.next()?.parse().ok()?;
        if parts.next().is_some() {
            return None;
        }
        Some((x, z))
    }
    /// `_s1_0` at the end of a tile name.
    fn parse_sub(text: &str) -> Option<(u8, u8)> {
        let (sub_x, sub_y) = text.strip_prefix("_s")?.split_once('_')?;
        Some((sub_x.parse().ok()?, sub_y.parse().ok()?))
    }
    let text = match name.strip_prefix("1GRASS_tile_") {
        Some(rest) => rest,
        None => name.rsplit_once("__tile_")?.1,
    };
    let (cell, sub) = match text.find("_s") {
        Some(at) => (&text[..at], Some(parse_sub(&text[at..])?)),
        None => (text, None),
    };
    let (cell_x, cell_z) = parse_pair(cell)?;
    Some((cell_x, cell_z, sub))
}

/// Which photo tile of a terrain cell something is: the cell index and, for a cell cut into slots
/// next to the route, the slot it is (`None` for a whole cell).
pub type TerrainTileKey = (i32, i32, Option<(u8, u8)>);

/// Composes the aerial photos of the corridor tiles into one PNG covering the whole stage, with
/// the ground box `[min_x, min_z, max_x, max_z]` in local metres that it covers.
///
/// The Content Manager card needs one picture of the area, not one per tile, and the tiles are
/// already in memory by the time the export runs. Tiles of the landscape ring lie far outside the
/// stage and would only shrink it, so they are left out.
pub fn corridor_photo_mosaic(
    tiles: &[TerrainTileTexture],
    cell_size_m: f32,
) -> Option<(Vec<u8>, [f32; 4])> {
    let indoor: Vec<&TerrainTileTexture> = tiles
        .iter()
        // The card is a picture of the place: ground painted where no photo exists would only
        // draw a map of what the painter guessed.
        .filter(|tile| tile.cell_x < LANDSCAPE_CELL_MIRROR && !tile.synthetic)
        .collect();
    if indoor.is_empty() {
        return None;
    }
    // The card is a thumbnail: decoding every tile of a corridor that spans hundreds of them
    // would cost more than the picture is worth, so such a build keeps the stylized card.
    if indoor.len() > MAX_CARD_TILES {
        return None;
    }
    let min_cx = indoor.iter().map(|t| t.cell_x).min()?;
    let max_cx = indoor.iter().map(|t| t.cell_x).max()?;
    let min_cz = indoor.iter().map(|t| t.cell_z).min()?;
    let max_cz = indoor.iter().map(|t| t.cell_z).max()?;
    let columns = (max_cx - min_cx + 1) as u32;
    let rows = (max_cz - min_cz + 1) as u32;
    // One mosaic pixel per 2 m of ground keeps the card sharp at 1024 x 576 without carrying a
    // full-resolution copy of every tile.
    let side = ((cell_size_m.max(1.0) / 2.0).round() as u32).clamp(16, 256);
    let width = columns * side;
    let height = rows * side;
    let mut canvas = vec![0u8; (width * height * 4) as usize];
    for pixel in canvas.as_chunks_mut::<4>().0 {
        pixel.copy_from_slice(&[58, 62, 60, 255]);
    }
    let mut landed = 0usize;
    for tile in &indoor {
        let Ok((tile_w, tile_h, rgba)) = crate::dds::decode_image_rgba8(&tile.bytes) else {
            continue;
        };
        if tile_w == 0 || tile_h == 0 {
            continue;
        }
        landed += 1;
        // A cell cut into slots puts each of its photos in its own quarter of the cell's square.
        let split = u32::from(tile.slot.split_count());
        let slot = (side / split).max(1);
        let origin_x = (tile.cell_x - min_cx) as u32 * side + u32::from(tile.slot.sub_x) * slot;
        // `+Z` is south, so the northern row of the mosaic is the northern tile.
        let origin_y = (tile.cell_z - min_cz) as u32 * side + u32::from(tile.slot.sub_y) * slot;
        for dy in 0..slot {
            let sy = (dy * tile_h / slot).min(tile_h - 1);
            for dx in 0..slot {
                let sx = (dx * tile_w / slot).min(tile_w - 1);
                let src = ((sy * tile_w + sx) * 4) as usize;
                let dst = (((origin_y + dy) * width + origin_x + dx) * 4) as usize;
                canvas[dst..dst + 4].copy_from_slice(&rgba[src..src + 4]);
            }
        }
    }
    if landed == 0 {
        return None;
    }
    let png = crate::kn5::encode_rgba_png(width, height, &canvas).ok()?;
    Some((
        png,
        [
            min_cx as f32 * cell_size_m,
            min_cz as f32 * cell_size_m,
            (max_cx + 1) as f32 * cell_size_m,
            (max_cz + 1) as f32 * cell_size_m,
        ],
    ))
}

/// Mirrors `terracorsa_road_solver::landscape::FAR_TILE_KEY_BASE`: a terrain tile whose `cell_x`
/// reaches it belongs to the landscape ring and not to the corridor.
const LANDSCAPE_CELL_MIRROR: i32 = 1_000_000;

/// Most corridor tiles the Content Manager card is composed from. A stage of a few kilometres
/// fits with room to spare; a much longer corridor keeps the stylized card instead of paying to
/// decode and mosaic a small thumbnail of it.
const MAX_CARD_TILES: usize = 256;

/// Gives every terrain tile mesh its own material and embeds that tile's photo.
///
/// Only the tiles this scene draws are embedded, so a per-cell `.kn5` never carries the textures
/// of the whole stage. Meshes that do not belong to a terrain tile are left untouched.
pub fn apply_terrain_tiles_to_scene(
    scene: &mut Kn5Scene,
    tiles: &[TerrainTileTexture],
    details: &[PhotoTextureInput],
) -> TerrainTileReport {
    let photos = TilePhotos::Borrowed(tiles);
    apply_terrain_tiles_to_scene_with_mode(scene, photos, details, false, None)
}

/// The aerial photos a scene binds, and whether that scene may keep them.
///
/// The photos of a stage are the second biggest thing a build holds after the meshes, and a scene
/// that embedded a copy of every one of them held them twice until it was written. A build that
/// owns the table lets the scene take each photo instead of copying it, which is only correct for
/// the photo no later file binds; [`TilePhotos::Borrowed`] is the same table seen by every other
/// caller, and copies.
enum TilePhotos<'a> {
    /// Borrowed: the scene gets a copy of every photo it binds.
    Borrowed(&'a [TerrainTileTexture]),
    /// Owned by the caller: a photo listed in `movable` is moved into the scene, not copied.
    Owned {
        tiles: &'a mut Vec<TerrainTileTexture>,
        movable: &'a HashSet<TerrainTileKey>,
    },
}

impl TilePhotos<'_> {
    fn as_slice(&self) -> &[TerrainTileTexture] {
        match self {
            Self::Borrowed(tiles) => tiles,
            Self::Owned { tiles, .. } => tiles,
        }
    }

    fn is_empty(&self) -> bool {
        self.as_slice().is_empty()
    }

    /// The photo of `key` as the scene's texture: moved out of the table when this scene is its
    /// last reader, copied otherwise.
    fn take_bytes(&mut self, key: &TerrainTileKey, index: usize) -> Vec<u8> {
        match self {
            Self::Borrowed(tiles) => tiles[index].bytes.clone(),
            Self::Owned { tiles, movable } => {
                if movable.contains(key) {
                    std::mem::take(&mut tiles[index].bytes)
                } else {
                    tiles[index].bytes.clone()
                }
            }
        }
    }
}

fn apply_terrain_tiles_to_scene_with_mode(
    scene: &mut Kn5Scene,
    mut photos: TilePhotos<'_>,
    details: &[PhotoTextureInput],
    plain_only: bool,
    ground: Option<&crate::ground_dress::Ground>,
) -> TerrainTileReport {
    // The photos are addressed by index so the loop below can move one out of the table while it
    // reads the others.
    let by_cell: std::collections::HashMap<TerrainTileKey, usize> = photos
        .as_slice()
        .iter()
        .enumerate()
        .map(|(index, tile)| (tile.slot.key(tile.cell_x, tile.cell_z), index))
        .collect();

    let mut used = std::collections::BTreeSet::new();
    collect_terrain_tiles(&scene.root, &mut used);
    let used: Vec<TerrainTileKey> = used
        .into_iter()
        .filter_map(|key| match by_cell.contains_key(&key) {
            true => Some(key),
            // The surface core can cut a cell into slots the photo plan only knew as a whole one
            // (a cell the road grid did not cut): its own photo is the best there is for them.
            false => {
                let whole_cell = (key.0, key.1, None);
                by_cell.contains_key(&whole_cell).then_some(whole_cell)
            }
        })
        .collect();
    if used.is_empty() {
        return TerrainTileReport::default();
    }

    let grass_base = scene
        .materials
        .iter()
        .find(|material| material.name.eq_ignore_ascii_case("mat_grass"))
        .cloned()
        .unwrap_or_else(|| {
            Kn5Material::standard_per_pixel("mat_grass", "grass.png", 0.27, 0.26, 0.02, 4.0)
        });
    let detail_set = if plain_only || (details.is_empty() && ground.is_none()) {
        None
    } else {
        crate::ground_textures::detail_layers().ok()
    };
    // Metres one unit of the tile's photo UV covers, read off the meshes of the tile itself: the
    // detail periods are real metres, and the meshes of a cell do not all span the cell.
    let tile_metres_per_uv = terrain_tile_metres_per_uv(&scene.root);
    let shapes = crate::ground_dress::tile_shapes(&scene.root, &|key| {
        if by_cell.contains_key(&key) {
            key
        } else {
            (key.0, key.1, None)
        }
    });

    // The photo and the mask of a tile depend only on its own photo and ground. They are dressed
    // a few at a time, in the order the tiles are bound: dressing the whole file at once held a
    // second copy of every photo until the scene was written. A photo that cannot be decoded
    // stays as it came, without layers.
    const DRESS_BATCH: usize = 16;
    let mut dressed: Vec<Option<crate::ground_dress::DressedTile>> = Vec::new();
    let mut material_ids = std::collections::HashMap::new();
    for (used_index, cell) in used.iter().enumerate() {
        let slot = used_index % DRESS_BATCH;
        if slot == 0 {
            dressed = used[used_index..(used_index + DRESS_BATCH).min(used.len())]
                .par_iter()
                .map(|cell| {
                    let tile = &photos.as_slice()[by_cell[cell]];
                    let with_mask = detail_set.is_some() && !tile.plain;
                    crate::ground_dress::dress_tile(
                        &tile.bytes,
                        shapes.get(cell),
                        ground,
                        with_mask,
                    )
                    .ok()
                })
                .collect();
        }
        let index = by_cell[cell];
        let (texture_name, material_name, plain, tile_size_m) = {
            let tile = &photos.as_slice()[index];
            (
                tile.texture_name.clone(),
                tile.material.clone(),
                tile.plain,
                tile.tile_size_m,
            )
        };
        if !scene
            .textures
            .iter()
            .any(|texture| texture.name == texture_name)
        {
            // The table gives its copy up either way; the reworked photo is what goes in.
            let original = photos.take_bytes(cell, index);
            let bytes = dressed[slot]
                .as_mut()
                .map_or(original, |tile| std::mem::take(&mut tile.photo));
            scene
                .textures
                .push(Kn5Texture::new(texture_name.clone(), bytes));
        }
        let material_id = match scene
            .materials
            .iter()
            .position(|material| material.name == material_name)
        {
            Some(index) => index,
            None => {
                let mut material = grass_base.clone();
                material.name = material_name.clone();
                if plain_only || plain {
                    bind_plain_terrain_material(&mut material, &texture_name);
                } else if let Some((layers, normal)) = detail_set {
                    let mask_name = format!("{}_mask.png", material_name);
                    if let Some(mask) = dressed[slot]
                        .as_mut()
                        .and_then(|tile| tile.mask.take())
                    {
                        if !scene
                            .textures
                            .iter()
                            .any(|texture| texture.name == mask_name)
                        {
                            scene
                                .textures
                                .push(Kn5Texture::new(mask_name.clone(), mask));
                        }
                        ensure_detail_textures(scene, layers, normal);
                        material.shader = "ksMultilayer_fresnel_nm".to_string();
                        material.texture_mappings = vec![
                            TextureMapping::diffuse(texture_name.clone()),
                            TextureMapping {
                                name: "txMask".to_string(),
                                slot: 1,
                                texture_name: mask_name,
                            },
                        ];
                        let tile_m = tile_metres_per_uv
                            .get(cell)
                            .copied()
                            .unwrap_or_else(|| f64::from(tile_size_m).max(1.0));
                        for (slot, detail) in ["txDetailR", "txDetailG", "txDetailB", "txDetailA"]
                            .into_iter()
                            .zip(crate::ground_textures::LAYER_NAMES)
                        {
                            material.texture_mappings.push(TextureMapping {
                                name: slot.to_string(),
                                slot: material.texture_mappings.len() as i32,
                                texture_name: detail.to_string(),
                            });
                        }
                        // En `ksMultilayer_fresnel_nm` el normal de detalle va en `txDetailNM`
                        // (así lo usan las pistas de Kunos); `txNormal` no lo lee. El slot 21 es
                        // el que ocupa en las suyas; el enlace va por nombre, pero igualarlo no
                        // cuesta nada.
                        material.texture_mappings.push(TextureMapping {
                            name: "txDetailNM".to_string(),
                            slot: 21,
                            texture_name: TERRAIN_DETAIL_NORMAL_TEXTURE.to_string(),
                        });
                        let mut mults = [1.0_f32; 4];
                        for (layer, name) in ["multR", "multG", "multB", "multA"]
                            .into_iter()
                            .enumerate()
                        {
                            // El periodo de cada loseta se separa un poco del de la vecina: las
                            // mismas cuatro capas al mismo paso forman una cuadrícula que desde el
                            // coche se lee como un patrón.
                            let period_m = TERRAIN_DETAIL_PERIODS_M[layer]
                                * crate::detail_textures::tile_period_factor(cell.0, cell.1, layer);
                            let value = ((tile_m / period_m) as f32 * 100.0).round() / 100.0;
                            let value = value.max(1.0);
                            mults[layer] = value;
                            if let Some(prop) = material
                                .properties
                                .iter_mut()
                                .find(|prop| prop.name.eq_ignore_ascii_case(name))
                            {
                                prop.value_a = value;
                            } else {
                                material
                                    .properties
                                    .push(ShaderProperty::scalar(name, value));
                            }
                        }
                        // El shader multiplica la mezcla de detalles por `magicMult`: sin él vale 0
                        // y el terreno sale negro (y la autoexposición quema todo lo demás). Vale
                        // lo que devuelve su brillo a la foto; sin reflejo de Fresnel, que en el
                        // campo solo daría brillos de asfalto mojado.
                        for (name, value) in [
                            ("ksAlphaRef", 0.0),
                            ("magicMult", TERRAIN_MAGIC_MULT),
                            ("fresnelC", 0.0),
                            ("fresnelEXP", 4.0),
                            ("fresnelMaxLevel", 0.0),
                        ] {
                            if !material
                                .properties
                                .iter()
                                .any(|prop| prop.name.eq_ignore_ascii_case(name))
                            {
                                material
                                    .properties
                                    .push(ShaderProperty::scalar(name, value));
                            }
                        }
                        // `detailNMMult` es un `vec2` en `value_b` en las pistas de Kunos (el
                        // normal de detalle se muestrea con las UV de la capa que elige la
                        // máscara); como escalar en `value_a` el motor lo lee como (0, 0) y el
                        // normal no hace nada.
                        let normal_mult = [mults[0], mults[0]];
                        material.properties.retain(|prop| {
                            !prop.name.eq_ignore_ascii_case("detailNMMult")
                        });
                        material.properties.push(ShaderProperty::vec2(
                            "detailNMMult",
                            normal_mult,
                        ));
                    } else {
                        bind_plain_terrain_material(&mut material, &texture_name);
                    }
                } else {
                    bind_plain_terrain_material(&mut material, &texture_name);
                }
                scene.materials.push(material);
                scene.materials.len() - 1
            }
        };
        material_ids.insert(*cell, material_id);
    }

    bind_terrain_meshes(&mut scene.root, &material_ids);
    TerrainTileReport {
        tiles_bound: used.len(),
    }
}

/// Metres each of the four detail layers repeats over, before the per-tile variation: at 1024 px
/// that is two millimetres per texel, with the rock finer so it reads as rock.
const TERRAIN_DETAIL_PERIODS_M: [f64; 4] = [2.0, 2.1, 2.0, 1.1];

/// How much the shader multiplies the blend of the layers by: their mean is
/// [`crate::detail_textures::DETAIL_MEAN_SRGB`], and this gives the macro colour its brightness
/// back.
const TERRAIN_MAGIC_MULT: f32 = 255.0 / crate::detail_textures::DETAIL_MEAN_SRGB;

/// Puts the four ground layers (grass, dry grass, earth, rock: `txDetailR..txDetailA`, the order
/// of the tile masks) and their normal map into the scene.
fn ensure_detail_textures(scene: &mut Kn5Scene, layers: &[Vec<u8>; 4], normal: &[u8]) {
    let named = crate::ground_textures::LAYER_NAMES
        .into_iter()
        .zip(layers.iter().map(Vec::as_slice))
        .chain([(TERRAIN_DETAIL_NORMAL_TEXTURE, normal)]);
    for (name, bytes) in named {
        if !scene.textures.iter().any(|texture| texture.name == name) {
            scene.textures.push(Kn5Texture::new(name, bytes.to_vec()));
        }
    }
}

/// `.kn5` name of the terrain's detail normal map.
const TERRAIN_DETAIL_NORMAL_TEXTURE: &str = "terrain_detail_normal.png";

/// Metres one unit of each tile's photo UV covers.
///
/// The photo UVs are normalised to the box the mesh was cut from, which is the cell for a tile the
/// mesh generator does not split and half of it for a piece of a cell it does cut in four: taking
/// the period from `tile_size_m` instead gave the whole-strip tiles half the intended period and
/// repeated their photo once per quarter.
///
/// A tile's material is shared by every mesh of the tile, and the meshes do not all span the same
/// box (the verge of the same cell carries the UV of the whole cell). The value is the
/// area-weighted median of the meshes, not their mean, so the period of the ground the tile is
/// mostly made of is the one the material is set for. Nothing depends on the transform of a node
/// either, as a translation or a turn leaves both areas alone.
fn terrain_tile_metres_per_uv(root: &Kn5Node) -> HashMap<TerrainTileKey, f64> {
    let mut meshes: HashMap<TerrainTileKey, Vec<(f64, f64)>> = HashMap::new();
    collect_tile_metres_per_uv(root, &mut meshes);
    meshes
        .into_iter()
        .map(|(key, mut measured)| {
            measured.sort_by(|a, b| a.0.partial_cmp(&b.0).expect("metres per UV"));
            let total: f64 = measured.iter().map(|(_, area)| *area).sum();
            let mut walked = 0.0_f64;
            let mut median = measured[0].0;
            for (metres, area) in measured {
                walked += area;
                if walked >= total * 0.5 {
                    median = metres;
                    break;
                }
            }
            (key, median)
        })
        .collect()
}

fn collect_tile_metres_per_uv(node: &Kn5Node, out: &mut HashMap<TerrainTileKey, Vec<(f64, f64)>>) {
    match node {
        Kn5Node::Dummy { children, .. } => {
            for child in children {
                collect_tile_metres_per_uv(child, out);
            }
        }
        Kn5Node::Mesh(mesh) => {
            if let Some(key) = terrain_tile_from_mesh_name(&mesh.name) {
                let (mut world_area, mut uv_area) = (0.0_f64, 0.0_f64);
                for triangle in mesh.indices.as_chunks::<3>().0 {
                    let corners = triangle.map(|index| mesh.vertices[index as usize]);
                    let [a, b, c] = corners.map(|vertex| vertex.position);
                    let (ab, ac) = (
                        [b[0] - a[0], b[1] - a[1], b[2] - a[2]],
                        [c[0] - a[0], c[1] - a[1], c[2] - a[2]],
                    );
                    let cross = [
                        ab[1] * ac[2] - ab[2] * ac[1],
                        ab[2] * ac[0] - ab[0] * ac[2],
                        ab[0] * ac[1] - ab[1] * ac[0],
                    ];
                    world_area += 0.5
                        * f64::from(
                            (cross[0] * cross[0] + cross[1] * cross[1] + cross[2] * cross[2]).sqrt(),
                        );
                    let [uv_a, uv_b, uv_c] = corners.map(|vertex| vertex.uv);
                    uv_area += 0.5
                        * f64::from(
                            ((uv_b[0] - uv_a[0]) * (uv_c[1] - uv_a[1])
                                - (uv_b[1] - uv_a[1]) * (uv_c[0] - uv_a[0]))
                                .abs(),
                        );
                }
                if world_area > 1e-9 && uv_area > 1e-12 {
                    let metres = (world_area / uv_area).sqrt();
                    out.entry(key).or_default().push((metres, world_area));
                }
            }
            for child in &mesh.children {
                collect_tile_metres_per_uv(child, out);
            }
        }
    }
}

fn bind_plain_terrain_material(material: &mut Kn5Material, texture_name: &str) {
    material.shader = "ksPerPixel".to_string();
    if let Some(mapping) = material
        .texture_mappings
        .iter_mut()
        .find(|mapping| mapping.name.eq_ignore_ascii_case("txDiffuse"))
    {
        mapping.texture_name = texture_name.to_string();
    } else {
        material
            .texture_mappings
            .push(TextureMapping::diffuse(texture_name));
    }
    // The photo is that tile's own aerial picture, drawn once over it: the mesh UV of a terrain
    // tile goes from 0 to 1 across the tile, so repeating it four times (the grass base's scale)
    // would tile a mountain range four times.
    if let Some(property) = material
        .properties
        .iter_mut()
        .find(|property| property.name.eq_ignore_ascii_case("uv_scale"))
    {
        property.value_a = 1.0;
    } else {
        material
            .properties
            .push(ShaderProperty::scalar("uv_scale", 1.0));
    }
}

fn collect_terrain_tiles(node: &Kn5Node, out: &mut std::collections::BTreeSet<TerrainTileKey>) {
    match node {
        Kn5Node::Dummy { children, .. } => {
            for child in children {
                collect_terrain_tiles(child, out);
            }
        }
        Kn5Node::Mesh(mesh) => {
            if let Some(key) = terrain_tile_from_mesh_name(&mesh.name) {
                out.insert(key);
            }
            for child in &mesh.children {
                collect_terrain_tiles(child, out);
            }
        }
    }
}

/// The aerial photos a scene binds: the tile each grass mesh names plus, for a cell the surface
/// core cut into slots the photo plan never knew, the whole-cell photo the binding falls back to.
///
/// `staged` is the table of photos the build holds, so a key nothing carries is left out: it is
/// the set of photos that scene reads, and the one the exporter hands out for the last time.
fn bound_terrain_photos(
    scene: &Kn5Scene,
    staged: &HashSet<TerrainTileKey>,
) -> HashSet<TerrainTileKey> {
    let mut named = std::collections::BTreeSet::new();
    collect_terrain_tiles(&scene.root, &mut named);
    let mut bound = HashSet::new();
    for key in named {
        if staged.contains(&key) {
            bound.insert(key);
        }
        let whole_cell = (key.0, key.1, None);
        if staged.contains(&whole_cell) {
            bound.insert(whole_cell);
        }
    }
    bound
}

fn bind_terrain_meshes(    node: &mut Kn5Node,
    material_ids: &std::collections::HashMap<TerrainTileKey, usize>,
) {
    match node {
        Kn5Node::Dummy { children, .. } => {
            for child in children {
                bind_terrain_meshes(child, material_ids);
            }
        }
        Kn5Node::Mesh(mesh) => {
            if let Some(key) = terrain_tile_from_mesh_name(&mesh.name) {
                // The surface core can cut a cell into slots the photo plan only knew as a whole
                // one (a cell the road grid did not cut): the slot takes the photo of its cell
                // instead of being left with the plain grass material.
                let whole_cell = (key.0, key.1, None);
                if let Some(material_id) = material_ids
                    .get(&key)
                    .or_else(|| material_ids.get(&whole_cell))
                {
                    mesh.material_id = *material_id;
                }
            }
            for child in &mut mesh.children {
                bind_terrain_meshes(child, material_ids);
            }
        }
    }
}

/// A single `.kn5` file unit within a [`TrackPackageInput`].
///
/// Single-`.kn5` exports pass one chunk (e.g. `track.kn5`), while Low-RAM or
/// Medium-profile exports pass multiple chunks (`tile_0_0.kn5`, `tile_0_1.kn5`,
/// or `terrain.kn5`, `roads.kn5`, `buildings.kn5`).
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Kn5ChunkInput {
    pub filename: String,
    pub lod_in: f32,
    pub lod_out: f32,
    pub scene: Kn5Scene,
    /// Optional explicit world AABB `[min, max]` for CSP live streaming manifests.
    pub world_bounds: Option<([f32; 3], [f32; 3])>,
}

impl Kn5ChunkInput {
    pub fn new(filename: impl Into<String>, scene: Kn5Scene) -> Self {
        Self {
            filename: filename.into(),
            lod_in: 0.0,
            lod_out: 0.0,
            scene,
            world_bounds: None,
        }
    }

    pub fn with_lod(mut self, lod_in: f32, lod_out: f32) -> Self {
        self.lod_in = lod_in;
        self.lod_out = lod_out;
        self
    }

    pub fn with_bounds(mut self, min: [f32; 3], max: [f32; 3]) -> Self {
        self.world_bounds = Some((min, max));
        self
    }
}

/// Simulator-agnostic intermediate track package consumed by [`SimExporter`] backends.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct TrackPackageInput {
    pub slug: String,
    pub name: String,
    /// Body of the card's description. May be empty; the exporter adds the TerraCorsa credit.
    pub description: String,
    pub country: String,
    /// OSM place nearest to the track; empty leaves the city out of the card.
    pub city: String,
    pub author: String,
    pub tags: Vec<String>,
    pub track_kind: TrackKind,
    pub length_m: f32,
    pub width_m: f32,
    pub pitboxes: u32,
    /// Optional configurable number of starting grid & pitbox slots (`1..=64`).
    /// When `None`, defaults to `12` (Circuit), `2` (RallyStage), or `16` (FreeRoam).
    pub grid_slots: Option<usize>,
    pub origin_lat: f64,
    pub origin_lon: f64,
    /// Sources actually downloaded and baked into this track; drives `ATTRIBUTION.txt`.
    #[serde(default)]
    pub data_sources: Vec<AttributionSource>,
    /// Declarative provider attributions (from `providers/*.toml`) actually used in this build.
    #[serde(default)]
    pub provider_attributions: Vec<ProviderAttributionNotice>,
    pub kn5_chunks: Vec<Kn5ChunkInput>,
    pub spawns: TrackSpawns,
    pub fast_lane: Vec<AiSplinePoint>,
    pub street_lights: Vec<StreetLightInput>,
    pub cameras: Vec<TrackCamera>,
    pub outline_points: Vec<[f32; 2]>,
    pub sun_pitch_deg: f32,
    pub sun_heading_deg: f32,
    pub enable_csp_live: bool,
    pub csp_live_config: CspLiveConfig,
    /// Optional satellite/aerial orthophoto texture `(filename, bytes)` embedded
    /// into `.kn5` chunks and bound to `mat_grass` / `terrain` (`txDiffuse`,
    /// `uv_scale = 1.0`).
    #[serde(default)]
    pub terrain_ortho_texture: Option<(String, Vec<u8>)>,
    /// One orthophoto per terrain tile. When non-empty it replaces the single box texture above:
    /// each `terrain_rXcZ` material gets its own image and the meshes are rebound by name.
    #[serde(default)]
    pub terrain_tiles: Vec<TerrainTileTexture>,
    /// Side of the corridor tiles in meters, so the Content Manager card can mosaic their photos.
    #[serde(default)]
    pub terrain_tile_size_m: f32,
    /// Surface keys the scenes actually name (`ROAD`, `GRASS`, ...), so `data/surfaces.ini` carries
    /// only the blocks the track drives on. Empty writes the whole catalogue.
    #[serde(default)]
    pub used_surfaces: Vec<String>,
    /// Aerial photo of the stage and the ground box `[min_x, min_z, max_x, max_z]` in local metres
    /// it covers, for `ui/preview.png`. `None` keeps the stylized card.
    #[serde(default)]
    pub preview_photo: Option<(Vec<u8>, [f32; 4])>,
    /// CC0 photo textures read from the user cache, already decoded to raw bytes.
    /// Textures a chunk does not bind are skipped, so the same list is passed to every chunk.
    #[serde(default)]
    pub photo_textures: Vec<PhotoTextureInput>,
    /// `tree_atlas.png` composed from the CC0 bark and leaf photographs, as PNG bytes. A chunk
    /// that draws no trees keeps the procedural atlas.
    #[serde(default)]
    pub tree_atlas_png: Option<Vec<u8>>,
    /// `sign_atlas.png` rasterized from downloaded official SVGs at the profile's resolution.
    /// When `None`, chunks keep the default procedural sign atlas.
    #[serde(default)]
    pub sign_atlas_png: Option<Vec<u8>>,
    /// True when the area had no DEM and the user accepted a flat track; `README_TRACK.txt`
    /// then says the terrain is flat on purpose instead of letting it pass as real relief.
    #[serde(default)]
    pub flat_terrain_by_choice: bool,
}

impl Default for TrackPackageInput {
    fn default() -> Self {
        Self {
            slug: "terracorsa_track".to_string(),
            name: "TerraCorsa Track".to_string(),
            description: "Generated by TerraCorsa".to_string(),
            country: "Spain".to_string(),
            city: "TerraCorsa".to_string(),
            author: "TerraCorsa".to_string(),
            tags: vec!["terracorsa".to_string(), "road".to_string()],
            track_kind: TrackKind::RallyStage,
            length_m: 0.0,
            width_m: 8.0,
            pitboxes: 8,
            grid_slots: None,
            origin_lat: 37.1773,
            origin_lon: -3.5986,
            data_sources: Vec::new(),
            provider_attributions: Vec::new(),
            kn5_chunks: Vec::new(),
            spawns: TrackSpawns::default(),
            fast_lane: Vec::new(),
            street_lights: Vec::new(),
            cameras: Vec::new(),
            outline_points: Vec::new(),
            sun_pitch_deg: 35.0,
            sun_heading_deg: 45.0,
            enable_csp_live: false,
            csp_live_config: CspLiveConfig::default(),
            terrain_ortho_texture: None,
            terrain_tiles: Vec::new(),
            terrain_tile_size_m: 0.0,
            used_surfaces: Vec::new(),
            preview_photo: None,
            photo_textures: Vec::new(),
            tree_atlas_png: None,
            sign_atlas_png: None,
            flat_terrain_by_choice: false,
        }
    }
}

/// Alias for [`TrackPackageInput`] representing a full track export request.
pub type TrackExportRequest = TrackPackageInput;

/// Summary returned by [`SimExporter::export`].
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ExportReport {
    pub target: SimulatorTarget,
    pub output_dir: PathBuf,
    pub files_written: Vec<PathBuf>,
    pub kn5_files: Vec<String>,
    pub total_vertices: usize,
    pub total_triangles: usize,
    pub split_meshes: usize,
    pub warnings: Vec<String>,
}

/// Multi-simulator track exporter contract.
pub trait SimExporter {
    /// Target simulator identifier.
    fn target(&self) -> SimulatorTarget;

    /// Human-readable simulator label.
    fn display_name(&self) -> &'static str;

    /// Whether this backend is ready for full binary export.
    fn is_supported(&self) -> bool;

    /// Exports `input` into `output_dir`.
    fn export(&self, input: &TrackPackageInput, output_dir: &Path) -> Result<ExportReport>;
}

/// Production exporter for **Assetto Corsa (2014)** + Custom Shaders Patch.
#[derive(Debug, Default, Clone, Copy)]
pub struct AssettoCorsaExporter;

impl AssettoCorsaExporter {
    pub const fn new() -> Self {
        Self
    }

    /// Writes the track with scenes that [`prepare_kn5_scenes`] already produced.
    ///
    /// The desktop app prepares the scenes once to build the 3D preview and hands them here, so
    /// the photographs are decoded once and the preview cannot drift from the `.kn5` on disk.
    pub fn export_prepared(
        &self,
        input: &TrackPackageInput,
        prepared_scenes: Vec<Kn5Scene>,
        output_dir: &Path,
    ) -> Result<ExportReport> {
        self.export_with_prepared(input, Some(prepared_scenes), output_dir)
    }

    /// Consumes `input.kn5_chunks` one chunk at a time, preparing, writing to disk, invoking
    /// `on_scene` (e.g. to encode the 3D preview), and immediately dropping each scene.
    pub fn export_streaming(
        &self,
        input: &mut TrackPackageInput,
        output_dir: &Path,
        mut on_scene: impl FnMut(&str, &Kn5Scene),
    ) -> Result<ExportReport> {
        if input.kn5_chunks.is_empty() {
            return Err(AcFormatsError::InvalidInput(
                "TrackPackageInput.kn5_chunks must contain at least one .kn5 chunk".to_string(),
            ));
        }
        let (ai_dir, data_dir, ui_dir, ext_dir) = prepare_export_dirs(output_dir)?;
        let target_slots = target_slots_for(input);
        let resolved_spawns =
            resolve_grid_and_pit_spawns(&input.spawns, &input.fast_lane, target_slots);
        cleanup::prune_previous_export(output_dir)?;

        let chunks = std::mem::take(&mut input.kn5_chunks);
        let mut files_written = Vec::new();
        let mut total_vertices = 0usize;
        let mut total_triangles = 0usize;
        let mut split_meshes = 0usize;

        // The aerial photos of the stage are the second biggest thing a build holds after the
        // meshes. A scene that copied every photo it binds held them twice until it was written,
        // so each photo is moved into the scene that reads it last instead (see `TilePhotos`).
        let mut tiles = std::mem::take(&mut input.terrain_tiles);
        // Where the car can drive, taken from every chunk before any of them is written.
        let drive = crate::lighten::DriveField::from_chunks(&chunks);
        let staged: HashSet<TerrainTileKey> = tiles
            .iter()
            .map(|tile| tile.slot.key(tile.cell_x, tile.cell_z))
            .collect();
        let bound: Vec<HashSet<TerrainTileKey>> = chunks
            .iter()
            .map(|chunk| bound_terrain_photos(&chunk.scene, &staged))
            .collect();
        // The chunks are written smallest first. The biggest one (the terrain file with the
        // trees) is written last, once the smaller files have dropped their scenes and their
        // photos: writing it first held the whole track plus every aerial photo in memory at
        // the moment the biggest file was prepared. The lists that follow the export (the
        // models, the file manifest) keep the order the chunks came in.
        let mut chunk_bytes: Vec<(usize, usize)> = chunks
            .iter()
            .enumerate()
            .map(|(index, chunk)| {
                let mut bytes = 0usize;
                chunk.scene.for_each_mesh(&mut |mesh| {
                    bytes += mesh.vertices.len() * size_of::<crate::Kn5Vertex>()
                        + mesh.indices.len() * size_of::<u32>();
                });
                bytes += chunk.scene.textures.iter().map(|t| t.data.len()).sum::<usize>();
                (bytes, index)
            })
            .collect();
        chunk_bytes.sort_unstable_by(|a, b| a.0.cmp(&b.0).then(a.1.cmp(&b.1)));
        let order: Vec<usize> = chunk_bytes.iter().map(|(_, index)| *index).collect();
        let mut last_use: HashMap<TerrainTileKey, usize> = HashMap::new();
        for (position, &index) in order.iter().enumerate() {
            for key in &bound[index] {
                last_use.insert(*key, position);
            }
        }
        let mut slot_of: Vec<usize> = vec![usize::MAX; chunks.len()];
        for (position, &index) in order.iter().enumerate() {
            slot_of[index] = position;
        }
        let mut prepared: Vec<Option<Kn5ChunkInput>> = (0..chunks.len()).map(|_| None).collect();
        for (index, chunk) in chunks.into_iter().enumerate() {
            prepared[slot_of[index]] = Some(chunk);
        }
        let mut kn5_files: Vec<String> = vec![String::new(); prepared.len()];
        let mut model_entries: Vec<ModelEntry> = Vec::with_capacity(prepared.len());
        model_entries.resize_with(prepared.len(), || ModelEntry::new(String::new(), 0.0, 0.0));
        let mut csp_slots: Vec<Option<CspLiveCell>> = vec![None; prepared.len()];
        for (position, chunk) in prepared.into_iter().enumerate() {
            let Some(chunk) = chunk else { continue };
            let index = order[position];
            let filename = chunk.filename;
            let lod_in = chunk.lod_in;
            let lod_out = chunk.lod_out;
            let world_bounds = chunk.world_bounds;
            let movable: HashSet<TerrainTileKey> = bound[index]
                .iter()
                .filter(|key| last_use.get(*key) == Some(&position))
                .copied()
                .collect();
            let mut scene = prepare_single_kn5_scene_taking(
                input,
                &mut tiles,
                &movable,
                index,
                chunk.scene,
                &resolved_spawns,
            )?;
            crate::lighten::lighten_scene(&mut scene, &drive);
            // The preview draws the meshes the game draws, and with the textures: it sees the
            // scene once lightened, exactly as the file will carry it.
            on_scene(&filename, &scene);
            check_textures_embedded(&filename, &scene)?;
            let kn5_path = output_dir.join(&filename);
            let stats = write_kn5_file(&scene, &kn5_path)?;
            total_vertices += stats.total_vertices;
            total_triangles += stats.total_triangles;
            split_meshes += stats.split_meshes;

            if input.enable_csp_live {
                csp_slots[index] = Some(csp_live_cell_for(&filename, world_bounds, &scene));
            }
            files_written.push(kn5_path);
            model_entries[index] = ModelEntry::new(filename.clone(), lod_in, lod_out);
            kn5_files[index] = filename;
        }
        let csp_cells: Vec<CspLiveCell> = csp_slots.into_iter().flatten().collect();
        input.terrain_tiles = tiles;

        write_export_sidecars(
            input,
            output_dir,
            &ai_dir,
            &data_dir,
            &ui_dir,
            &ext_dir,
            &resolved_spawns,
            target_slots,
            files_written,
            kn5_files,
            model_entries,
            csp_cells,
            total_vertices,
            total_triangles,
            split_meshes,
        )
    }
}

/// Refuses a `.kn5` with a material that names a texture the same file does not carry.
///
/// The game looks a texture up inside the file of the material and nowhere else: a binding that
/// points at another `.kn5` of the track draws the whole mesh in magenta.
fn check_textures_embedded(filename: &str, scene: &Kn5Scene) -> Result<()> {
    let carried: HashSet<&str> = scene.textures.iter().map(|t| t.name.as_str()).collect();
    for material in &scene.materials {
        for mapping in &material.texture_mappings {
            if !carried.contains(mapping.texture_name.as_str()) {
                return Err(AcFormatsError::InvalidInput(format!(
                    "{filename}: material {} names the texture {}, which the file does not carry",
                    material.name, mapping.texture_name
                )));
            }
        }
    }
    Ok(())
}

fn prepare_export_dirs(output_dir: &Path) -> Result<(PathBuf, PathBuf, PathBuf, PathBuf)> {
    let ai_dir = output_dir.join("ai");
    let data_dir = output_dir.join("data");
    let ui_dir = output_dir.join("ui");
    let ext_dir = output_dir.join("extension");
    fs::create_dir_all(&ai_dir)?;
    fs::create_dir_all(&data_dir)?;
    fs::create_dir_all(&ui_dir)?;
    fs::create_dir_all(&ext_dir)?;
    Ok((ai_dir, data_dir, ui_dir, ext_dir))
}

fn target_slots_for(input: &TrackPackageInput) -> usize {
    input
        .grid_slots
        .map(|n| n.clamp(1, 64))
        .unwrap_or_else(|| default_grid_slots(input.track_kind))
}

fn csp_live_cell_for(
    filename: &str,
    world_bounds: Option<([f32; 3], [f32; 3])>,
    scene: &Kn5Scene,
) -> CspLiveCell {
    let (min_b, max_b) = world_bounds.unwrap_or_else(|| compute_scene_bounds(scene));
    let center = [
        0.5 * (min_b[0] + max_b[0]),
        0.5 * (min_b[1] + max_b[1]),
        0.5 * (min_b[2] + max_b[2]),
    ];
    let cell_id = filename.strip_suffix(".kn5").unwrap_or(filename).to_string();
    CspLiveCell {
        id: cell_id,
        file: filename.to_string(),
        center,
        bounds_min: min_b,
        bounds_max: max_b,
    }
}

impl SimExporter for AssettoCorsaExporter {
    fn target(&self) -> SimulatorTarget {
        SimulatorTarget::AssettoCorsa
    }

    fn display_name(&self) -> &'static str {
        "Assetto Corsa (2014)"
    }

    fn is_supported(&self) -> bool {
        true
    }

    fn export(&self, input: &TrackPackageInput, output_dir: &Path) -> Result<ExportReport> {
        self.export_with_prepared(input, None, output_dir)
    }
}

impl AssettoCorsaExporter {
    fn export_with_prepared(
        &self,
        input: &TrackPackageInput,
        prepared_scenes: Option<Vec<Kn5Scene>>,
        output_dir: &Path,
    ) -> Result<ExportReport> {
        if input.kn5_chunks.is_empty() {
            return Err(AcFormatsError::InvalidInput(
                "TrackPackageInput.kn5_chunks must contain at least one .kn5 chunk".to_string(),
            ));
        }

        let (ai_dir, data_dir, ui_dir, ext_dir) = prepare_export_dirs(output_dir)?;

        let target_slots = target_slots_for(input);
        let resolved_spawns =
            resolve_grid_and_pit_spawns(&input.spawns, &input.fast_lane, target_slots);
        let prepared_scenes = match prepared_scenes {
            Some(scenes) => {
                if scenes.len() != input.kn5_chunks.len() {
                    return Err(AcFormatsError::InvalidInput(format!(
                        "{} prepared scenes for {} chunks",
                        scenes.len(),
                        input.kn5_chunks.len()
                    )));
                }
                scenes
            }
            None => prepare_kn5_scenes_with_spawns(input, &resolved_spawns)?,
        };

        let mut files_written = Vec::new();
        let mut kn5_files = Vec::new();
        let mut model_entries = Vec::with_capacity(input.kn5_chunks.len());
        let mut csp_cells = Vec::with_capacity(input.kn5_chunks.len());
        let mut total_vertices = 0usize;
        let mut total_triangles = 0usize;
        let mut split_meshes = 0usize;

        // La exportación anterior dejó sus .kn5 y sus configuraciones aquí; AC carga todo lo que
        // encuentre, así que primero se retira lo que escribió TerraCorsa (y solo eso).
        cleanup::prune_previous_export(output_dir)?;

        // 1. Write .kn5 files (the spawn/timing dummies already ride in chunk 0)
        for (chunk, scene) in input
            .kn5_chunks
            .iter()
            .zip(prepared_scenes)
        {
            check_textures_embedded(&chunk.filename, &scene)?;
            let kn5_path = output_dir.join(&chunk.filename);
            let stats = write_kn5_file(&scene, &kn5_path)?;
            total_vertices += stats.total_vertices;
            total_triangles += stats.total_triangles;
            split_meshes += stats.split_meshes;

            files_written.push(kn5_path);
            kn5_files.push(chunk.filename.clone());
            model_entries.push(ModelEntry::new(
                chunk.filename.clone(),
                chunk.lod_in,
                chunk.lod_out,
            ));

            if input.enable_csp_live {
                csp_cells.push(csp_live_cell_for(&chunk.filename, chunk.world_bounds, &scene));
            }
        }

        write_export_sidecars(
            input,
            output_dir,
            &ai_dir,
            &data_dir,
            &ui_dir,
            &ext_dir,
            &resolved_spawns,
            target_slots,
            files_written,
            kn5_files,
            model_entries,
            csp_cells,
            total_vertices,
            total_triangles,
            split_meshes,
        )
    }
}

#[allow(clippy::too_many_arguments)]
fn write_export_sidecars(
    input: &TrackPackageInput,
    output_dir: &Path,
    ai_dir: &Path,
    data_dir: &Path,
    ui_dir: &Path,
    ext_dir: &Path,
    spawns: &TrackSpawns,
    target_slots: usize,
    mut files_written: Vec<PathBuf>,
    kn5_files: Vec<String>,
    model_entries: Vec<ModelEntry>,
    csp_cells: Vec<CspLiveCell>,
    total_vertices: usize,
    total_triangles: usize,
    split_meshes: usize,
) -> Result<ExportReport> {
        let mut warnings = Vec::new();

        // 2. Write models.ini
        let models_path = output_dir.join("models.ini");
        fs::write(&models_path, generate_models_ini(&model_entries))?;
        files_written.push(models_path);

        // 3. Write AI splines
        let closed_loop = input.track_kind == TrackKind::Circuit;
        if input.fast_lane.len() >= 2 {
            let fast_path = ai_dir.join("fast_lane.ai");
            write_ai_file(&input.fast_lane, closed_loop, None, &fast_path)?;
            files_written.push(fast_path);
        } else {
            warnings.push("fast_lane has fewer than 2 points; skipped ai/fast_lane.ai".to_string());
        }

        // The pit lane runs from the pit boxes this export is about to write as `AC_PIT_*` to the
        // point ahead where it joins the racing line; without boxes or without a line there is
        // nothing to describe and no file is written.
        let pit_lane = crate::pit_lane::pit_lane_spline(&spawns.pits, &input.fast_lane);
        if pit_lane.len() >= 2 {
            let pit_path = ai_dir.join("pit_lane.ai");
            write_ai_file(&pit_lane, false, Some(0), &pit_path)?;
            files_written.push(pit_path);
        } else {
            warnings.push("no pit box to start from; skipped ai/pit_lane.ai".to_string());
        }

        // 4. Write data/surfaces.ini, data/cameras.ini, data/lighting.ini
        let surfaces_path = data_dir.join("surfaces.ini");
        fs::write(
            &surfaces_path,
            generate_surfaces_ini_for(input.enable_csp_live, &input.used_surfaces),
        )?;
        files_written.push(surfaces_path);

        let spline_positions: Vec<[f32; 3]> =
            input.fast_lane.iter().map(|p| p.position).collect();
        let cameras = if input.cameras.is_empty() {
            auto_cameras_from_points(&spline_positions, 6)
        } else {
            input.cameras.clone()
        };
        let cameras_path = data_dir.join("cameras.ini");
        fs::write(&cameras_path, generate_cameras_ini(&cameras, "TV1"))?;
        files_written.push(cameras_path);

        let lighting_path = data_dir.join("lighting.ini");
        fs::write(
            &lighting_path,
            generate_lighting_ini(input.sun_pitch_deg, input.sun_heading_deg),
        )?;
        files_written.push(lighting_path);

        // 5. Write data/map.ini + map.png + ui/outline.png + ui/preview.png
        let outline_2d: Vec<[f32; 2]> = if !input.outline_points.is_empty() {
            input.outline_points.clone()
        } else {
            input
                .fast_lane
                .iter()
                .map(|p| [p.position[0], p.position[2]])
                .collect()
        };
        let proj = MapProjection::from_points(&outline_2d, 512, 32);

        let map_ini_path = data_dir.join("map.ini");
        fs::write(&map_ini_path, generate_map_ini(&proj))?;
        files_written.push(map_ini_path);

        let map_png_path = output_dir.join("map.png");
        fs::write(&map_png_path, render_map_png(&outline_2d, &proj)?)?;
        files_written.push(map_png_path);

        // The card images share one fixed 16:9 canvas: Content Manager superposes them.
        let card = MapProjection::for_card(&outline_2d);

        let outline_png_path = ui_dir.join("outline.png");
        fs::write(&outline_png_path, render_outline_png(&outline_2d, &card)?)?;
        files_written.push(outline_png_path);

        let preview_png_path = ui_dir.join("preview.png");
        // With the aerial photo already in the package, the card shows the real ground with the
        // route drawn on it; without one it keeps the stylized card it has always had.
        let photo_card = input
            .preview_photo
            .as_ref()
            .filter(|(bytes, _)| !bytes.is_empty())
            .and_then(|(bytes, rect)| {
                render_preview_png_on_photo(&outline_2d, &card, bytes, *rect)
            });
        let preview_bytes = match photo_card {
            Some(bytes) => bytes,
            None => render_preview_png(&outline_2d, &card)?,
        };
        fs::write(&preview_png_path, preview_bytes)?;
        files_written.push(preview_png_path);

        // 6. Write ui/ui_track.json + README_TRACK.txt + ATTRIBUTION.txt
        let ui_json_path = ui_dir.join("ui_track.json");
        fs::write(
            &ui_json_path,
            generate_ui_track_json_with_pitboxes(input, target_slots as u32)?,
        )?;
        files_written.push(ui_json_path);

        let readme_path = output_dir.join("README_TRACK.txt");
        fs::write(
            &readme_path,
            generate_readme_track(
                &input.name,
                &input.slug,
                input.origin_lat,
                input.origin_lon,
                input.flat_terrain_by_choice,
            ),
        )?;
        files_written.push(readme_path);

        let attribution_path = output_dir.join("ATTRIBUTION.txt");
        fs::write(
            &attribution_path,
            generate_attribution_txt_with_providers(
                &input.data_sources,
                &input.provider_attributions,
            ),
        )?;
        files_written.push(attribution_path);

        // 7. Write extension/ext_config.ini (+ optional extension/lua/script.lua)
        let ext_cfg_path = ext_dir.join("ext_config.ini");
        let mut ext_config =
            generate_ext_config_ini(input.origin_lat, input.origin_lon, &input.street_lights);
        if !input.terrain_tiles.is_empty() {
            // 3D grass goes on the ground of the tiles and on the plain grass of the banks.
            let mut ground: std::collections::BTreeSet<&str> = input
                .terrain_tiles
                .iter()
                .filter(|tile| !tile.plain)
                .map(|tile| tile.material.as_str())
                .collect();
            ground.insert("mat_grass");
            let ground: Vec<String> = ground.into_iter().map(str::to_string).collect();
            ext_config.push_str(&crate::configs::generate_grass_fx_section(&ground));
            let grass_dir = ext_dir.join("grass_fx");
            fs::create_dir_all(&grass_dir)?;
            let blades = crate::ground_textures::blade_atlas_png()?;
            let blades_path = ext_dir.join(crate::configs::GRASS_FX_TEXTURE);
            fs::write(&blades_path, crate::dds::encode_image_to_dds(&blades)?)?;
            files_written.push(blades_path);
        }
        fs::write(&ext_cfg_path, ext_config)?;
        files_written.push(ext_cfg_path);

        if input.enable_csp_live {
            let mut live_cfg = input.csp_live_config.clone();
            if live_cfg.track_slug.is_empty() || live_cfg.track_slug == "terracorsa_track" {
                live_cfg.track_slug = input.slug.clone();
            }
            let lua_dir = ext_dir.join("lua");
            fs::create_dir_all(&lua_dir)?;
            let manifest_path = lua_dir.join("cell_manifest.json");
            fs::write(
                &manifest_path,
                generate_cell_manifest_json(&csp_cells, &live_cfg)?,
            )?;
            files_written.push(manifest_path);

            let lua_path = lua_dir.join("script.lua");
            fs::write(&lua_path, generate_csp_live_lua(&csp_cells, &live_cfg))?;
            files_written.push(lua_path);
        }

        // The manifest is what lets the next export retire exactly these files and nothing else.
        cleanup::write_track_manifest(output_dir, &files_written)?;

        Ok(ExportReport {
            target: SimulatorTarget::AssettoCorsa,
            output_dir: output_dir.to_path_buf(),
            files_written,
            kn5_files,
            total_vertices,
            total_triangles,
            split_meshes,
            warnings,
        })
}

/// Documented scaffold/stub exporter for **Assetto Corsa Rally** (future expansion).
///
/// This type plugs into the [`SimExporter`] interface so the CLI, pipeline, and UI
/// can expose Assetto Corsa Rally as a selectable target while keeping binary
/// generation decoupled until the official AC Rally stage SDK / `.pak` / UE5
/// terrain & pacenote specification is finalized.
///
/// Planned Assetto Corsa Rally pipeline outputs:
/// - `stage_manifest.json` (origin GPS, stage length, surface breakdown)
/// - `heightmap_r16.raw` / road spline (`spline.json`)
/// - `pacenotes.json` (curvature-derived codriver calls)
/// - `surfaces_manifest.json` (asphalt / gravel / dirt / snow grip profiles)
#[derive(Debug, Default, Clone, Copy)]
pub struct AcRallyExporterStub;

impl AcRallyExporterStub {
    pub const fn new() -> Self {
        Self
    }

    /// Generates a JSON manifest preview describing what the future AC Rally
    /// exporter will emit for a given [`TrackPackageInput`].
    pub fn planned_manifest(&self, input: &TrackPackageInput) -> Result<String> {
        #[derive(Serialize)]
        struct RallyManifestScaffold<'a> {
            simulator: &'static str,
            status: &'static str,
            slug: &'a str,
            name: &'a str,
            origin_lat: f64,
            origin_lon: f64,
            length_m: f32,
            spline_points: usize,
            planned_artifacts: [&'static str; 4],
        }

        let scaffold = RallyManifestScaffold {
            simulator: "Assetto Corsa Rally",
            status: "stub_scaffold",
            slug: &input.slug,
            name: &input.name,
            origin_lat: input.origin_lat,
            origin_lon: input.origin_lon,
            length_m: input.length_m,
            spline_points: input.fast_lane.len(),
            planned_artifacts: [
                "stage_manifest.json",
                "heightmap_r16.raw",
                "road_spline.json",
                "pacenotes.json",
            ],
        };
        Ok(serde_json::to_string_pretty(&scaffold)?)
    }
}

impl SimExporter for AcRallyExporterStub {
    fn target(&self) -> SimulatorTarget {
        SimulatorTarget::AssettoCorsaRally
    }

    fn display_name(&self) -> &'static str {
        "Assetto Corsa Rally (Experimental / Coming Soon)"
    }

    fn is_supported(&self) -> bool {
        false
    }

    fn export(&self, _input: &TrackPackageInput, _output_dir: &Path) -> Result<ExportReport> {
        Err(AcFormatsError::UnsupportedSimulator(
            "Assetto Corsa Rally exporter is currently a scaffold stub; select Assetto Corsa (2014) for full binary export".to_string(),
        ))
    }
}

fn resolve_grid_and_pit_spawns(
    spawns: &TrackSpawns,
    fast_lane: &[AiSplinePoint],
    target_slots: usize,
) -> TrackSpawns {
    let mut out = spawns.clone();

    let anchor_start = out.starts.first().copied().unwrap_or_else(|| {
        let pos = fast_lane
            .first()
            .map(|p| p.position)
            .unwrap_or([0.0, 0.0, 0.0]);
        let fwd = if fast_lane.len() >= 2 {
            [
                fast_lane[1].position[0] - fast_lane[0].position[0],
                0.0,
                fast_lane[1].position[2] - fast_lane[0].position[2],
            ]
        } else {
            [0.0, 0.0, 1.0]
        };
        SpawnTransform::new(pos, fwd)
    });

    let fwd_xz = normalize_xz(anchor_start.forward);
    let right_xz = [-fwd_xz[2], 0.0, fwd_xz[0]];

    if out.starts.len() > target_slots {
        out.starts.truncate(target_slots);
    } else {
        let existing_len = out.starts.len();
        for i in existing_len..target_slots {
            let row = i / 2;
            let col = i % 2;
            let side = if col == 0 { -1.8 } else { 1.8 };
            let back_dist = (row as f32) * 7.0 + (col as f32) * 3.0;
            let pos = [
                anchor_start.position[0] - fwd_xz[0] * back_dist + right_xz[0] * side,
                anchor_start.position[1],
                anchor_start.position[2] - fwd_xz[2] * back_dist + right_xz[2] * side,
            ];
            out.starts.push(SpawnTransform::new(pos, fwd_xz));
        }
    }

    let anchor_pit = out.pits.first().copied().unwrap_or_else(|| {
        SpawnTransform::new(
            [
                anchor_start.position[0] + right_xz[0] * 6.0,
                anchor_start.position[1],
                anchor_start.position[2] + right_xz[2] * 6.0,
            ],
            fwd_xz,
        )
    });

    let pit_fwd = normalize_xz(anchor_pit.forward);
    let pit_step = if out.pits.len() >= 2 {
        [
            out.pits[1].position[0] - out.pits[0].position[0],
            out.pits[1].position[1] - out.pits[0].position[1],
            out.pits[1].position[2] - out.pits[0].position[2],
        ]
    } else {
        [pit_fwd[0] * 6.5, 0.0, pit_fwd[2] * 6.5]
    };

    if out.pits.len() > target_slots {
        out.pits.truncate(target_slots);
    } else {
        let existing_len = out.pits.len();
        for i in existing_len..target_slots {
            let pos = [
                anchor_pit.position[0] + pit_step[0] * (i as f32),
                anchor_pit.position[1] + pit_step[1] * (i as f32),
                anchor_pit.position[2] + pit_step[2] * (i as f32),
            ];
            out.pits.push(SpawnTransform::new(pos, pit_fwd));
        }
    }

    out
}

fn normalize_xz(v: [f32; 3]) -> [f32; 3] {
    let len = (v[0] * v[0] + v[2] * v[2]).sqrt();
    if len > 1e-5 {
        [v[0] / len, 0.0, v[2] / len]
    } else {
        [0.0, 0.0, 1.0]
    }
}

fn inject_spawns_into_scene(scene: &mut Kn5Scene, spawns: &TrackSpawns) {
    let Kn5Node::Dummy { children, .. } = &mut scene.root else {
        return;
    };

    let mut existing: HashSet<String> = children.iter().map(|c| c.name().to_string()).collect();

    let mut push_dummy = |name: String, st: SpawnTransform| {
        if existing.insert(name.clone()) {
            children.push(Kn5Node::dummy(name, st.to_kn5_transform(), Vec::new()));
        }
    };

    for (i, &st) in spawns.starts.iter().enumerate() {
        push_dummy(format!("AC_START_{i}"), st);
    }
    for (i, &st) in spawns.pits.iter().enumerate() {
        push_dummy(format!("AC_PIT_{i}"), st);
    }
    if let Some(st) = spawns.hotlap_start {
        push_dummy("AC_HOTLAP_START_0".to_string(), st);
    }
    if let Some((l, r)) = spawns.ab_start {
        push_dummy("AC_AB_START_L".to_string(), l);
        push_dummy("AC_AB_START_R".to_string(), r);
    }
    if let Some((l, r)) = spawns.ab_finish {
        push_dummy("AC_AB_FINISH_L".to_string(), l);
        push_dummy("AC_AB_FINISH_R".to_string(), r);
    }
    for (i, &(l, r)) in spawns.timing_gates.iter().enumerate() {
        push_dummy(format!("AC_TIME_{i}_L"), l);
        push_dummy(format!("AC_TIME_{i}_R"), r);
    }
}

fn compute_scene_bounds(scene: &Kn5Scene) -> ([f32; 3], [f32; 3]) {
    let mut min = [f32::INFINITY; 3];
    let mut max = [f32::NEG_INFINITY; 3];
    let mut found = false;
    collect_node_bounds(&scene.root, &mut min, &mut max, &mut found);
    if !found {
        ([-50.0, 0.0, -50.0], [50.0, 10.0, 50.0])
    } else {
        (min, max)
    }
}

fn collect_node_bounds(
    node: &Kn5Node,
    min: &mut [f32; 3],
    max: &mut [f32; 3],
    found: &mut bool,
) {
    match node {
        Kn5Node::Dummy { children, .. } => {
            for c in children {
                collect_node_bounds(c, min, max, found);
            }
        }
        Kn5Node::Mesh(mesh) => {
            collect_mesh_bounds(mesh, min, max, found);
            for c in &mesh.children {
                collect_node_bounds(c, min, max, found);
            }
        }
    }
}

fn collect_mesh_bounds(
    mesh: &Kn5Mesh,
    min: &mut [f32; 3],
    max: &mut [f32; 3],
    found: &mut bool,
) {
    for v in &mesh.vertices {
        *found = true;
        for i in 0..3 {
            min[i] = min[i].min(v.position[i]);
            max[i] = max[i].max(v.position[i]);
        }
    }
}

/// Embeds an aerial/satellite orthophoto texture into a [`Kn5Scene`] and binds
/// `mat_grass` / `terrain` `txDiffuse` to it with `uv_scale = 1.0`.
pub fn apply_terrain_ortho_to_scene(scene: &mut Kn5Scene, tex_name: &str, bytes: &[u8]) {
    if let Some(existing) = scene
        .textures
        .iter_mut()
        .find(|t| t.name.eq_ignore_ascii_case(tex_name))
    {
        existing.active = true;
        existing.data = bytes.to_vec();
    } else {
        scene
            .textures
            .push(Kn5Texture::new(tex_name.to_string(), bytes.to_vec()));
    }

    for mat in &mut scene.materials {
        if mat.name.eq_ignore_ascii_case("mat_grass") || mat.name.eq_ignore_ascii_case("terrain") {
            if let Some(diffuse) = mat
                .texture_mappings
                .iter_mut()
                .find(|m| m.name.eq_ignore_ascii_case("txDiffuse"))
            {
                diffuse.texture_name = tex_name.to_string();
            } else {
                mat.texture_mappings
                    .push(TextureMapping::diffuse(tex_name.to_string()));
            }
            if let Some(prop) = mat
                .properties
                .iter_mut()
                .find(|p| p.name.eq_ignore_ascii_case("uv_scale"))
            {
                prop.value_a = 1.0;
            } else {
                mat.properties.push(ShaderProperty::scalar("uv_scale", 1.0));
            }
        }
    }
}

type TintedAsphaltCache = Mutex<HashMap<(u64, u8), Vec<u8>>>;

static TINTED_ASPHALT_CACHE: OnceLock<TintedAsphaltCache> = OnceLock::new();

fn asphalt_photo_hash(bytes: &[u8]) -> u64 {
    let mut hasher = std::collections::hash_map::DefaultHasher::new();
    bytes.len().hash(&mut hasher);
    bytes.hash(&mut hasher);
    hasher.finish()
}

fn upsert_scene_texture(scene: &mut Kn5Scene, name: String, data: Vec<u8>) {
    if let Some(existing) = scene.textures.iter_mut().find(|t| t.name == name) {
        existing.active = true;
        existing.data = data;
    } else {
        scene.textures.push(Kn5Texture::new(name, data));
    }
}

/// Applies up to 5 quantized asphalt tones (`mat_asphalt_t0..=t4`) to surviving road materials.
///
/// When the CC0 asphalt photograph (`asphalt.png`) is available, each used tone tints a copy of
/// that photograph (preserving cracks, aggregate and tar patches). Without CC0 photos, the
/// procedural asphalt texture is tinted instead.
///
/// Whatever the source, every carriageway material becomes a `ksMultilayer_fresnel_nm`: the toned
/// tile is its macro layer and a neutral aggregate grain at ~1.5 mm per texel is its detail, which
/// is what the driver sees under the wheels. The masks and multipliers are the ones the reference
/// tracks of the game use (a constant mask, 8 m of UV over a 1.5 m grain).
pub(crate) fn apply_asphalt_tones(
    scene: &mut Kn5Scene,
    photos: &[PhotoTextureInput],
) -> Result<()> {
    let mut used_tones: Vec<u8> = scene
        .materials
        .iter()
        .filter_map(|m| parse_asphalt_tone_material(&m.name))
        .collect();
    used_tones.sort_unstable();
    used_tones.dedup();
    if used_tones.is_empty() {
        bind_asphalt_detail_layers(scene)?;
        return Ok(());
    }

    let asphalt_photo = photos.iter().find(|p| p.texture_name == "asphalt.png");
    let source_hash = asphalt_photo.map_or(0_u64, |p| asphalt_photo_hash(&p.color));
    let mut decoded_photo = None;

    let cache = TINTED_ASPHALT_CACHE.get_or_init(|| Mutex::new(HashMap::new()));
    for tone in used_tones {
        let tex_name = asphalt_tone_texture_name(tone).to_string();
        let tint_rgb = ASPHALT_TONE_TINTS[tone as usize];

        let cached = cache
            .lock()
            .ok()
            .and_then(|g| g.get(&(source_hash, tone)).cloned());
        let png_bytes = if let Some(cached) = cached {
            cached
        } else {
            let generated = if let Some(photo) = asphalt_photo {
                let base = match &decoded_photo {
                    Some(img) => img,
                    None => {
                        let img = resize_to_budget(decode_image(&photo.color)?, ASPHALT_TONE_TEXTURE_SIZE);
                        decoded_photo.insert(img)
                    }
                };
                let mut rgb = base.rgb.clone();
                // The tint rebuilds the whole tile from its own target luminance (the tone's
                // albedo) and keeps only the source's relative contrast, so the uncalibrated
                // photograph's darkness does not follow the tones into the export.
                tint_asphalt_rgb(&mut rgb, tint_rgb);
                encode_png(&rgb, base.width, base.height)?
            } else {
                // The tone sheet keeps the aggregate of the painted carriageway at the size the
                // photographic path ships, so both look the same grain at the same texel size.
                generate_tinted_procedural_png(
                    ProceduralTextureKind::Asphalt,
                    ASPHALT_TONE_TEXTURE_SIZE,
                    tint_rgb,
                )?
            };
            if let Ok(mut guard) = cache.lock() {
                guard.insert((source_hash, tone), generated.clone());
            }
            generated
        };

        upsert_scene_texture(scene, tex_name.clone(), png_bytes);

        for mat in &mut scene.materials {
            if parse_asphalt_tone_material(&mat.name) == Some(tone) {
                if let Some(diffuse) = mat
                    .texture_mappings
                    .iter_mut()
                    .find(|m| m.name.eq_ignore_ascii_case("txDiffuse"))
                {
                    diffuse.texture_name = tex_name.clone();
                } else {
                    mat.texture_mappings.push(TextureMapping::diffuse(tex_name.clone()));
                }
            }
        }
    }

    bind_asphalt_detail_layers(scene)
}

/// `.kn5` material names of a carriageway surface that gets the detail layer.
fn is_asphalt_detail_material(name: &str) -> bool {
    parse_asphalt_tone_material(name).is_some()
        || name.eq_ignore_ascii_case("mat_asphalt")
        || name.eq_ignore_ascii_case("mat_asphalt_worn")
}

static ASPHALT_DETAIL_TEXTURES: OnceLock<(Vec<u8>, Vec<u8>, Vec<u8>)> = OnceLock::new();

/// Aggregate grain, its normal map and the constant mask, painted once per process.
fn asphalt_detail_textures() -> Result<&'static (Vec<u8>, Vec<u8>, Vec<u8>)> {
    if ASPHALT_DETAIL_TEXTURES.get().is_none() {
        let size = crate::detail_textures::DETAIL_TEXTURE_SIZE;
        let baked = (
            crate::detail_textures::asphalt_grain_png(size)?,
            crate::detail_textures::asphalt_grain_normal_png(size)?,
            crate::detail_textures::constant_detail_mask_png()?,
        );
        let _ = ASPHALT_DETAIL_TEXTURES.set(baked);
    }
    ASPHALT_DETAIL_TEXTURES.get().ok_or_else(|| {
        AcFormatsError::InvalidInput("the asphalt detail textures could not be painted".to_string())
    })
}

/// Turns every carriageway material of the scene into a single-layer multi-layer material.
///
/// A `ksPerPixelNM` road has one 8 m tile: at 1.5 cm per texel from the cockpit the aggregate is
/// four screen pixels wide, which is the smear the comparison against a hand-made track shows. The
/// multi-layer shader keeps that tile as the macro layer and multiplies a 1024 px grain repeating
/// over 1.5 m on top of it, the normal included, which is the 1.5 mm the close-up needs.
fn bind_asphalt_detail_layers(scene: &mut Kn5Scene) -> Result<()> {
    let used = used_material_ids(&scene.root, scene.materials.len());
    let dressed: Vec<usize> = scene
        .materials
        .iter()
        .enumerate()
        .filter(|(index, material)| {
            used.contains(index) && is_asphalt_detail_material(&material.name)
        })
        .map(|(index, _)| index)
        .collect();
    if dressed.is_empty() {
        return Ok(());
    }
    let (grain, normal, mask) = asphalt_detail_textures()?;
    upsert_scene_texture(scene, crate::detail_textures::ASPHALT_GRAIN_TEXTURE.to_string(), grain.clone());
    upsert_scene_texture(
        scene,
        crate::detail_textures::ASPHALT_GRAIN_NORMAL_TEXTURE.to_string(),
        normal.clone(),
    );
    upsert_scene_texture(
        scene,
        crate::detail_textures::ASPHALT_DETAIL_MASK_TEXTURE.to_string(),
        mask.clone(),
    );
    for index in dressed {
        bind_asphalt_material(&mut scene.materials[index]);
    }
    Ok(())
}

/// Shader, samplers and multipliers of a carriageway material with its aggregate detail layer.
fn bind_asphalt_material(material: &mut Kn5Material) {
    use crate::detail_textures::{
        ASPHALT_DETAIL_MASK_TEXTURE, ASPHALT_DETAIL_NORMAL_PERIOD_M, ASPHALT_DETAIL_PERIOD_M,
        ASPHALT_GRAIN_NORMAL_TEXTURE, ASPHALT_GRAIN_TEXTURE,
    };
    let diffuse = material
        .texture_mappings
        .iter()
        .find(|mapping| mapping.name.eq_ignore_ascii_case("txDiffuse"))
        .map(|mapping| mapping.texture_name.clone())
        .unwrap_or_else(|| "asphalt.png".to_string());
    material.shader = "ksMultilayer_fresnel_nm".to_string();
    material.blend_mode = crate::kn5::BlendMode::Opaque;
    material.alpha_tested = false;
    material.depth_mode = crate::kn5::DepthMode::DepthNormal;
    let mut mappings = vec![
        TextureMapping::diffuse(diffuse),
        TextureMapping {
            name: "txMask".to_string(),
            slot: 1,
            texture_name: ASPHALT_DETAIL_MASK_TEXTURE.to_string(),
        },
    ];
    for (offset, name) in ["txDetailR", "txDetailG", "txDetailB", "txDetailA"]
        .into_iter()
        .enumerate()
    {
        mappings.push(TextureMapping {
            name: name.to_string(),
            slot: 2 + offset as i32,
            texture_name: ASPHALT_GRAIN_TEXTURE.to_string(),
        });
    }
    // Slot 21 is where the multi-layer materials of the reference keep their detail normal.
    mappings.push(TextureMapping {
        name: "txDetailNM".to_string(),
        slot: 21,
        texture_name: ASPHALT_GRAIN_NORMAL_TEXTURE.to_string(),
    });
    material.texture_mappings = mappings;

    // One layer on all four samplers, so the four multipliers are the same. The mesh UVs of a
    // carriageway cover 8 m, which is `mult` repeats of each layer.
    let mult = ASPHALT_TILE_M / ASPHALT_DETAIL_PERIOD_M;
    for name in ["multR", "multG", "multB", "multA"] {
        set_scalar_property(material, name, mult);
    }
    let normal_mult = ASPHALT_TILE_M / ASPHALT_DETAIL_NORMAL_PERIOD_M;
    material
        .properties
        .retain(|property| !property.name.eq_ignore_ascii_case("detailNMMult"));
    material
        .properties
        .push(ShaderProperty::vec2("detailNMMult", [normal_mult, normal_mult]));

    // The tone of a stretch is what says fresh or pale tarmac; the material keeps its calibrated
    // ambient and diffuse and takes the rest from the reference: a grazing-angle sheen as on a
    // slightly damp surface, and the shader's own `magicMult` (0 would drop the detail layers).
    set_scalar_property(material, "ksAlphaRef", 0.0);
    set_scalar_property(material, "ksSpecular", 0.0);
    set_scalar_property(material, "ksSpecularEXP", 8.0);
    set_scalar_property(material, "magicMult", ASPHALT_MAGIC_MULT);
    set_scalar_property(material, "fresnelC", 0.0);
    set_scalar_property(material, "fresnelEXP", 5.0);
    set_scalar_property(material, "fresnelMaxLevel", ASPHALT_FRESNEL_MAX_LEVEL);
}

/// `magicMult` of the carriageway: the value the reference asphalt material carries.
const ASPHALT_MAGIC_MULT: f32 = 1.15;

/// Level the grazing-angle reflection of the carriageway reaches.
///
/// The reference sits at 0.45, which gives a wet sheen to a dry road under a low sun; 0.25 keeps
/// some of it without painting the tarmac as if it had rained.
const ASPHALT_FRESNEL_MAX_LEVEL: f32 = 0.25;

/// Writes a scalar property, replacing whatever the material carried under that name.
fn set_scalar_property(material: &mut Kn5Material, name: &str, value: f32) {
    if let Some(property) = material
        .properties
        .iter_mut()
        .find(|property| property.name.eq_ignore_ascii_case(name))
    {
        *property = ShaderProperty::scalar(name, value);
    } else {
        material
            .properties
            .push(ShaderProperty::scalar(name, value));
    }
}

/// Ids of the materials a mesh of the tree draws.
fn used_material_ids(node: &Kn5Node, count: usize) -> HashSet<usize> {
    let mut out = HashSet::new();
    collect_used_material_ids(node, count, &mut out);
    out
}

fn collect_used_material_ids(node: &Kn5Node, count: usize, out: &mut HashSet<usize>) {
    match node {
        Kn5Node::Mesh(mesh) => {
            if mesh.material_id < count {
                out.insert(mesh.material_id);
            }
            for child in &mesh.children {
                collect_used_material_ids(child, count, out);
            }
        }
        Kn5Node::Dummy { children, .. } => {
            for child in children {
                collect_used_material_ids(child, count, out);
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::kn5::{build_surface_material, Kn5Mesh, Kn5Node, Kn5Vertex, Transform4x4};
    use crate::photo_textures::asphalt_tone_material_name;

    fn solid_png_with_speckle(size: u32, base: [u8; 3]) -> Vec<u8> {
        let mut rgb = Vec::with_capacity((size * size * 3) as usize);
        for y in 0..size {
            for x in 0..size {
                let delta: i16 = if (x + y) % 2 == 0 { -12 } else { 12 };
                rgb.push((i16::from(base[0]) + delta).clamp(0, 255) as u8);
                rgb.push((i16::from(base[1]) + delta).clamp(0, 255) as u8);
                rgb.push((i16::from(base[2]) + delta).clamp(0, 255) as u8);
            }
        }
        encode_png(&rgb, size, size).unwrap()
    }

    #[test]
    fn asphalt_tones_tint_cc0_photo_and_share_normal_map() {
        let mut scene = Kn5Scene::with_default_materials();
        let mat0_name = asphalt_tone_material_name(0);
        let mat4_name = asphalt_tone_material_name(4);
        let mat0_idx = scene.materials.len();
        scene.materials.push(build_surface_material(
            "mat_asphalt",
            mat0_name,
            asphalt_tone_texture_name(0),
        ));
        let mat4_idx = scene.materials.len();
        scene.materials.push(build_surface_material(
            "mat_asphalt",
            mat4_name,
            asphalt_tone_texture_name(4),
        ));

        let tri = |name: &str, mat_id: usize| {
            Kn5Node::Mesh(Kn5Mesh::visual(
                name,
                vec![
                    Kn5Vertex::new([0.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0]),
                    Kn5Vertex::new([1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [1.0, 0.0]),
                    Kn5Vertex::new([0.0, 0.0, 1.0], [0.0, 1.0, 0.0], [0.0, 1.0]),
                ],
                vec![0, 1, 2],
                mat_id,
            ))
        };
        scene.root = Kn5Node::dummy(
            "Root",
            Transform4x4::identity(),
            vec![tri("1ROAD_t0", mat0_idx), tri("1ROAD_t4", mat4_idx)],
        );

        let input = TrackPackageInput {
            kn5_chunks: vec![Kn5ChunkInput::new("track.kn5", scene)],
            photo_textures: vec![PhotoTextureInput {
                texture_name: "asphalt.png".to_string(),
                color: solid_png_with_speckle(8, [70, 70, 70]),
                normal: Some(solid_png_with_speckle(8, [128, 128, 255])),
                detail: None,
            }],
            ..Default::default()
        };

        let prepared = prepare_kn5_scenes(&input).unwrap();
        let out = &prepared[0];
        let m0 = out.materials.iter().find(|m| m.name == mat0_name).unwrap();
        let m4 = out.materials.iter().find(|m| m.name == mat4_name).unwrap();
        for material in [m0, m4] {
            assert_eq!(material.shader, "ksMultilayer_fresnel_nm");
            assert!(material
                .texture_mappings
                .iter()
                .any(|t| t.name == "txDetailNM" && t.texture_name == "asphalt_grain_normal.png"));
        }

        let tex0 = out.textures.iter().find(|t| t.name == "asphalt_t0.png").unwrap();
        let tex4 = out.textures.iter().find(|t| t.name == "asphalt_t4.png").unwrap();
        let d0 = decode_image(&tex0.data).unwrap();
        let d4 = decode_image(&tex4.data).unwrap();
        let mean_rgb = |rgb: &[u8]| -> [u8; 3] {
            let mut sum = [0.0_f64; 3];
            let n = (rgb.len() / 3).max(1) as f64;
            for px in rgb.as_chunks::<3>().0 {
                for k in 0..3 {
                    sum[k] += f64::from(px[k]);
                }
            }
            [
                (sum[0] / n).round() as u8,
                (sum[1] / n).round() as u8,
                (sum[2] / n).round() as u8,
            ]
        };
        let albedo = |rgb: &[u8]| crate::linear_alb_of_srgb(mean_rgb(rgb));
        // Every tone has to land in the asphalt band, and the palest one above the darkest: the
        // whole point of the quantized tones is that they read as asphalt while telling stretches
        // of road apart, so a tone outside the band is a bug even if it is the right order.
        for (label, rgb) in [("t0", &d0.rgb), ("t4", &d4.rgb)] {
            let a = albedo(rgb);
            assert!(
                (crate::ASPHALT_ALBEDO_MIN_LINEAR
                    ..=crate::ASPHALT_ALBEDO_MAX_LINEAR)
                    .contains(&a),
                "{label} da {a:.3} lineal, fuera de la banda del asfalto"
            );
        }
        let (a0, a4) = (albedo(&d0.rgb), albedo(&d4.rgb));
        assert!(
            a4 > a0 + 0.03,
            "el tono 4 ({a4:.3}) tiene que leerse más claro que el 0 ({a0:.3})"
        );
        // Detail (speckle variance) from the CC0 photo is preserved in the tinted texture.
        assert_ne!(d0.rgb[0], d0.rgb[3]);
    }
}
