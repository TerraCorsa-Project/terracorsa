// Copyright (C) 2026 TerraCorsa Contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

//! `terracorsa-ac-formats` — Native Assetto Corsa binary and configuration exporters.
//!
//! Provides a clean multi-simulator exporter architecture (`SimExporter`), a native
//! Kunos `.kn5` v5 binary writer with procedural fallback textures and automatic
//! 16-bit vertex-index mesh splitting, a binary `.ai` (`fast_lane.ai` / `pit_lane.ai`)
//! writer, Assetto Corsa & Custom Shaders Patch config/raster generators, and an
//! experimental CSP Lua live-streaming generator.

pub mod ai;
pub mod area_split;
pub mod banner;
mod bitmap_font;
pub mod cleanup;
pub mod configs;
pub mod conifer;
pub mod csp_live;
pub mod dds;
pub mod detail_textures;
pub mod exporter;
pub mod facade_atlas;
mod ground_dress;
pub mod ground_textures;
pub mod kn5;
pub mod kn5_read;
pub mod kn5_walk;
pub mod lighten;
pub mod photo_textures;
pub mod pit_lane;
pub mod preview_textures;
pub mod read_ahead;
pub mod sign_board;
pub mod sign_font;
mod simplify;
mod square;
mod textures;
pub mod tree_atlas;

use thiserror::Error;

/// Crate-wide error type for `terracorsa-ac-formats`.
#[derive(Debug, Error)]
pub enum AcFormatsError {
    #[error("I/O error: {0}")]
    Io(#[from] std::io::Error),

    #[error("JSON serialization error: {0}")]
    Json(#[from] serde_json::Error),

    #[error("PNG encoding error: {0}")]
    Png(String),

    #[error("Invalid DDS data: {0}")]
    Dds(String),

    #[error("Invalid KN5 data: {0}")]
    InvalidKn5(String),

    #[error("Invalid AI spline data: {0}")]
    InvalidAi(String),

    #[error("Invalid export input: {0}")]
    InvalidInput(String),

    #[error("Simulator '{0}' is not yet supported for full binary export")]
    UnsupportedSimulator(String),

    #[error("{0}")]
    SignFontUnavailable(String),
}

/// Convenience result alias for `terracorsa-ac-formats`.
pub type Result<T> = std::result::Result<T, AcFormatsError>;

pub use ai::{
    build_ai_records, read_ai_bytes, read_ai_file, resample_spline, write_ai_bytes, write_ai_file,
    AiHeader, AiPoint, AiPointExtra, AiSplineFile, AiSplinePoint, AI_FORMAT_VERSION,
    AI_MIN_POINT_GAP_M, AI_NO_GRID, AI_POINT_BYTES, AI_POINT_EXTRA_BYTES, AI_STEP_M,
};
pub use cleanup::{
    prune_previous_export, write_track_manifest, KNOWN_EXPORT_FILES, TRACK_MANIFEST_NAME,
};
pub use pit_lane::{pit_lane_spline, PIT_LANE_HALF_WIDTH_M, PIT_MERGE_AHEAD_M, PIT_SPEED_MPS};
pub use kn5_walk::{
    multiply, transform_direction, transform_point, walk_kn5_file, walk_kn5_reader, Kn5MaterialEntry,
    Kn5MeshEntry, Kn5MeshVisit, Kn5NodeEntry, Kn5ShaderProperty, Kn5Sink, Kn5TextureEntry,
    Kn5TextureKind, Kn5TextureMapping, Kn5WalkStats, IDENTITY, KN5_NODE_DUMMY, KN5_NODE_MESH,
};
pub use configs::{
    auto_cameras_from_points, camera_up, generate_cameras_ini, generate_ext_config_ini,
    generate_lighting_ini, generate_map_ini, generate_models_ini, generate_readme_track,
    generate_surfaces_ini, generate_surfaces_ini_for, generate_ui_track_json,
    is_valid_surface_key, render_map_png, render_outline_png, render_preview_png,
    surface_key_of_mesh, MapProjection, OUTLINE_BREAK, ModelEntry, StreetLightInput, TrackCamera,
    CARD_PREVIEW_HEIGHT, CARD_PREVIEW_WIDTH,
};
pub use csp_live::{
    generate_cell_manifest_json, generate_csp_live_lua, generate_csp_live_script,
    generate_live_surfaces_header, CspLiveCell, CspLiveConfig, DEFAULT_CSP_DAEMON_URL,
};
pub use exporter::{
    apply_terrain_ortho_to_scene, apply_terrain_tiles_to_scene, cached_default_textures,
    corridor_photo_mosaic,
    generate_attribution_txt, generate_attribution_txt_with_providers, prepare_kn5_scenes,
    prepare_single_kn5_scene_consuming, prepare_single_kn5_scene_taking,
    resolve_track_spawns, terrain_tile_from_mesh_name,
    terrain_tile_material_name, AcRallyExporterStub, AssettoCorsaExporter, AttributionSource,
    ExportReport, Kn5ChunkInput, ProviderAttributionNotice, SimExporter, SimulatorTarget,
    SpawnTransform, TerrainTileKey, TerrainTileReport, TerrainTileSlot, TerrainTileTexture,
    TrackExportRequest, TrackKind, TrackPackageInput, TrackSpawns,
};
pub use kn5::{
    append_prop_assets, append_prop_assets_with_boards, apply_sign_atlas, default_material_index,
    default_textures_named, estimate_kn5_byte_size, generate_dds_rgba8,
    generate_default_materials, DEFAULT_MATERIAL_NAMES,
    generate_default_textures, generate_procedural_png, generate_tinted_procedural_png,
    build_surface_material, is_physics_mesh_name, prop_textures, shared_vertices,
    sign_atlas_png,
    sign_atlas_png_with_svgs, sign_atlas_uv, split_mesh_16bit, town_plate_texture_name,
    town_plate_textures, town_plate_uv, tree_atlas_uv, tree_atlas_uv_inset, write_kn5_bytes,
    write_kn5_file, BlendMode, DepthMode,
    GROUND_CELL_BROOM, GROUND_CELL_EARTH, GROUND_CELL_LITTER, GROUND_CELL_PEBBLE,
    GROUND_CELL_ROCK, GROUND_CELL_SCRUB, GROUND_CELL_TUFT_DRY, GROUND_CELL_TUFT_GREEN,
    GROUND_COVER_CELLS, GROUND_COVER_COLUMNS, GROUND_COVER_HEIGHT, GROUND_COVER_ROWS,
    GROUND_COVER_SIZE, ground_cover_uv, ground_cover_uv_inset,
    Kn5Material, Kn5Mesh, Kn5Node, Kn5Scene, Kn5Texture, Kn5Vertex, Kn5WriteStats,
    ProceduralTextureKind, PropAssetIndices, ShaderProperty, TextureMapping, Transform4x4,
    KN5_MAGIC, KN5_MAX_VERTICES_U16, KN5_VERSION, SIGN_ATLAS_CELLS, SIGN_ATLAS_COLUMNS,
    SIGN_ATLAS_HEIGHT, SIGN_ATLAS_ROWS, SIGN_ATLAS_SIZE, SIGN_CELL_BACK, SIGN_CELL_BLUE_PLATE,
    SIGN_CELL_CHEVRON_LEFT, SIGN_CELL_CHEVRON_RIGHT, SIGN_CELL_SPEED_FIRST, SIGN_CELL_STOP,
    SIGN_CELL_TOWN_ENTRY, SIGN_CELL_TOWN_EXIT, SIGN_CELL_WARNING_CURVES_LEFT,
    SIGN_CELL_WARNING_CURVES_RIGHT, SIGN_CELL_WARNING_CURVE_LEFT, SIGN_CELL_WARNING_CURVE_RIGHT,
    SIGN_CELL_WARNING_LEVEL_CROSSING, SIGN_CELL_WARNING_LEVEL_CROSSING_BARRIERS,
    SIGN_CELL_WARNING_NARROWING, SIGN_CELL_WARNING_STEEP_ASCENT,
    SIGN_CELL_WARNING_STEEP_DESCENT, SIGN_CELL_YIELD, TREE_ATLAS_CELLS, TREE_ATLAS_COLUMNS,
    TREE_ATLAS_FOLIAGE_CELLS, TREE_ATLAS_HEIGHT, TREE_ATLAS_ROWS, TREE_ATLAS_SIZE,
    TREE_ATLAS_SPECIES_CELLS, TREE_CELL_BARK_DARK, TREE_CELL_BARK_PALE,
    TREE_CELL_BROOM_FOLIAGE, TREE_CELL_BROOM_SILHOUETTE, TREE_CELL_LARICIO_BOUGH,
    TREE_CELL_LARICIO_SILHOUETTE, TREE_CELL_LARICIO_SILHOUETTE_B, TREE_CELL_OAK_FOLIAGE_A,
    TREE_CELL_OAK_FOLIAGE_B, TREE_CELL_OAK_SILHOUETTE, TREE_CELL_OLMO_FOLIAGE_A,
    TREE_CELL_OLMO_FOLIAGE_B, TREE_CELL_OLMO_SILHOUETTE, TREE_CELL_PINE_BOUGH,
    TREE_CELL_PINE_SILHOUETTE, TREE_CELL_PINE_SILHOUETTE_B, TREE_CELL_POPLAR_FOLIAGE_A,
    TREE_CELL_POPLAR_FOLIAGE_B, TREE_CELL_POPLAR_SILHOUETTE, TREE_CELL_ROBLE_FOLIAGE_A,
    TREE_CELL_ROBLE_FOLIAGE_B, TREE_CELL_ROBLE_SILHOUETTE, TREE_CELL_SABINA_FOLIAGE_A,
    TREE_CELL_SABINA_FOLIAGE_B, TREE_CELL_SABINA_SILHOUETTE, TREE_CELL_SAUCE_FOLIAGE_A,
    TREE_CELL_SAUCE_FOLIAGE_B, TREE_CELL_SAUCE_SILHOUETTE, TREE_CELL_SHRUB_FOLIAGE,
    TREE_CELL_SHRUB_SILHOUETTE, TREE_SPECIES_WIDTH_RATIO, tree_atlas_is_bark_cell,
    tree_atlas_is_foliage_cell,
};
pub use bitmap_font::text_runs;
pub use sign_board::{
    board_text_is_paintable, sign_board_texture_name, sign_board_textures, sign_board_uv,
    BoardArrow, BoardRow, SignBoard, BOARD_HEIGHT, BOARD_WIDTH,
};
pub use banner::{banner_png, BannerKind, BANNER_HEIGHT, BANNER_WIDTH};
pub use dds::{
    dds_name, decode_dds_rgba8, decode_image_rgba8, encode_dds_rgba8_mipmapped,
    encode_image_to_dds, is_dds, parse_dds_header, scene_with_dds_textures, set_disk_cache_dir,
    DdsFormat, DdsHeaderInfo, DDS_HEADER_BYTES,
};
pub use sign_font::{
    country_code_from_traffic_sign, install_test_sign_font, sign_style_for_country,
    take_last_sign_font_load, SignFontError, SignFontLoad, SignStyle, CCRIGE_COMMIT,
    CCRIGE_FONT_SHA256, CCRIGE_FONT_URL, CCRIGE_LICENSE_SHA256, CCRIGE_LICENSE_URL,
    SIGN_FONT_ATTRIBUTION, SPAIN_SIGN_STYLE,
};
pub use photo_textures::{
    apply_photo_textures, asphalt_tone_material_name, asphalt_tone_texture_name,
    normal_texture_name, parse_asphalt_tone_material, photo_texture_name, PhotoTextureInput,
    PhotoTextureReport, ASPHALT_TONE_COUNT, ASPHALT_TONE_TEXTURE_SIZE, ASPHALT_TONE_TINTS,
    PHOTO_TEXTURE_SIZE,
};
pub use detail_textures::{
    asphalt_grain_normal_png, asphalt_grain_png, constant_detail_mask_png,
    ASPHALT_DETAIL_MASK_TEXTURE, ASPHALT_DETAIL_NORMAL_PERIOD_M, ASPHALT_DETAIL_PERIOD_M,
    ASPHALT_GRAIN_NORMAL_TEXTURE, ASPHALT_GRAIN_TEXTURE, DETAIL_MEAN_SRGB, DETAIL_TEXTURE_SIZE,
};
pub use preview_textures::{downscale_to_png, image_side};
pub use textures::{
    linear_alb_of_srgb, srgb_from_linear_alb, tree_painted_bounds, tree_silhouette_parts,
    TreeSilhouetteParts,
    ASPHALT_ALBEDO_MAX_LINEAR, ASPHALT_ALBEDO_MIN_LINEAR,
    ASPHALT_MID_ALBEDO_LINEAR, ASPHALT_TILE_M, ASPHALT_TILE_MM, ASPHALT_TILE_PX,
    ASPHALT_WORN_MID_ALBEDO_LINEAR, SHOULDER_MID_ALBEDO_LINEAR,
};
pub use tree_atlas::{
    apply_tree_atlas, tree_atlas_png, tree_atlas_png_for_season, TreeAtlasPhotos, TreeLeafPhoto,
    TreeSeason, TREE_ATLAS_TEXTURE,
};
