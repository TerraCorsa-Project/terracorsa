// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 TerraCorsa Contributors

//! Geospatial data providers (Overpass OSM, IGN España/PNOA/Catastro, Europe, and Global fallbacks).

pub mod cache;
mod cog;
pub mod europe_global;
pub mod http;
pub mod ign_roadlink;
pub mod manifest;
pub mod ortho;
pub mod ortho_grid;
pub mod osm;
pub mod overpass_tiles;
pub mod photos;
pub mod regions;
pub mod registry;
pub mod scheduler;
pub mod signs;
pub mod spain;
mod tiled_relief;

pub use cache::{
    default_geo_cache_dir, detect_image_extension, quantize_bbox, quantized_bbox_tag, DegradedCopy,
    DegradedRetryLedger, ElevationDiskCache, FetchOutcome, OrthoDiskCache, TileTally,
};
pub use europe_global::{
    GeoProvider, GeoProviderRegistry, GlobalFallbackProvider, IgnFranceProvider, SpainIgnProvider,
    SwisstopoProvider,
};
pub use http::{
    CurlHttpTransport, DownloadedFile, HttpMethod, HttpResponse, HttpTransport, MockHttpTransport,
    MockRequest,
};
pub use manifest::{
    load_builtin_manifests, load_manifests_from_dir, CapabilityKind, CapabilitySpec, CoverageKind,
    CoverageSpec, EpsgCode, LicenceSpec, ProtocolKind, ProviderManifest,
};
pub use ortho::{
    compose_ortho_mosaic, decode_ortho_image, plan_ortho_mosaic, terrain_tile_texture_side,
    MosaicPlan, MosaicTile, TerrainPhotoBand, ORTHO_FALLBACK_TILE_PX, ORTHO_MAX_TEXTURE_SIDE,
    ORTHO_MISSING_TILE_RGB, ORTHO_SOURCE_FINEST_METERS_PER_PIXEL, ORTHO_TARGET_METERS_PER_PIXEL,
    ORTHO_TILE_FAR_METERS_PER_PIXEL, ORTHO_TILE_MAX_SIDE, ORTHO_TILE_MID_DISTANCE_M,
    ORTHO_TILE_MID_METERS_PER_PIXEL, ORTHO_TILE_NEAR_DISTANCE_M, ORTHO_TILE_NEAR_METERS_PER_PIXEL,
    ORTHO_TILE_PIXELS,
};
pub use ortho_grid::{
    compose_ortho_from_grid, compose_ortho_rect_from_grid, local_rect_bounding_box,
    ortho_grid_columns, ortho_grid_level_for, ortho_grid_meters_per_pixel, ortho_grid_tile_at,
    ortho_grid_tiles_covering, OrthoGridImage, OrthoGridTile, ORTHO_GRID_MAX_LEVEL,
    ORTHO_GRID_MIN_LEVEL, ORTHO_GRID_TILE_PIXELS,
};
pub use osm::{
    default_building_height, defensive_tower_height_m, plan_extent_m, parse_overpass_json,
    NoopSleeper, OsmDiskCache, OverpassClient, QueryLimits, RetryPolicy, Sleeper,
    SyntheticOsmGenerator, ThreadSleeper, DEFENSIVE_TOWER_MAX_M, DEFENSIVE_TOWER_MIN_M,
    DEFAULT_OVERPASS_ENDPOINTS, UNMAPPED_HISTORIC_HEIGHT_LIMIT_M,
};
pub use overpass_tiles::{
    merge_payloads, payload_is_usable, payload_problem, quadrants, query_coordinate, tiles_at_depth,
    OVERPASS_MAX_TILE_DEPTH, OVERPASS_MIN_TILE_SPAN_M,
};
pub use photos::{
    photo_asset, sha256_hex, tree_texture, PhotoAsset, PhotoDownload, PhotoMap, PhotoMaps,
    PhotoSource, PhotoSurface, PhotoTextureCache, PhotoTextureDownloader, PhotoTextureStatus,
    TreeTextureAsset, TreeTextureKind, TreeTextureMaps, TreeTextureStatus, PHOTO_TEXTURES,
    PHOTO_TEXTURE_LICENSE, TREE_TEXTURES,
};
pub use registry::{
    wgs84_to_lv95, CapabilityAttribution, DeclarativeElevationProvider, DeclarativeOrthoProvider,
    OrthoProvider, OrthoProviderRegistry, ProviderCatalog, VectorProvider, VectorProviderRegistry,
};
pub use scheduler::{
    host_of_url, parse_retry_after, Clock, HostPermit, HostPolicy, HostScheduler, SystemClock,
    DEFAULT_HOST_CONCURRENCY, DEFAULT_HOST_MAX_ATTEMPTS,
};
pub use signs::{
    sign_svg_for_cell, sign_svg_for_code, SignDownloadSummary, SignSvgAsset, SignSvgCache,
    SignSvgDownloader, SignSvgStatus, SIGN_SVGS, SIGN_SVG_LICENSE,
};
pub use spain::{
    assign_catastro_building_uses, mdt_lattice_tiles, mdt_tile_coverage, mdt_tile_request,
    parse_ascii_grid, parse_catastro_buildings, parse_catastro_gml, parse_catastro_gml_parts,
    parse_catastro_parcels_gml, parse_elevation_payload, parse_geotiff_grid, parse_mdt_tile,
    stitch_elevation_tiles, stitch_mdt_tiles, CatastroBuilding, CatastroParcel, CatastroPart,
    CatastroTileData, CatastroWfsClient, IgnGridFormat, IgnMdtDataset, IgnWcsClient,
    OrthoGridFetch, OrthoMosaic, OrthoMosaicRequest, OrthoMetricRect, OrthoPhotoBatch,
    OrthoPhotoRequest, OrthoTilePhoto, PnoaTile, PnoaWmsClient, RasterCrs,
    CATASTRO_CP_WFS_BASE_URL, CATASTRO_WFS_BASE_URL, IGN_MDT_NATIVE_PIXEL_DEG,
    IGN_MDT_REQUEST_MARGIN_DEG, IGN_MDT_REQUEST_SPAN_DEG, IGN_MDT_TILE_DEG, IGN_PNOA_WMS_BASE_URL,
    IGN_WCS_BASE_URL, ORTHO_MAX_ATTEMPTS, PNOA_CACHE_TAG, PNOA_PROVIDER_NAME,
};
