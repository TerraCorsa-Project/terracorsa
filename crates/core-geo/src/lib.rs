// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 TerraCorsa Contributors

//! `terracorsa-core-geo`: Coordinate projection, geospatial data models, and multi-region
//! DEM / OSM / orthophoto / cadastre providers for TerraCorsa.

pub mod built_up;
pub mod country;
pub mod crs;
pub mod error;
pub mod proj;
pub mod providers;
pub mod square;
pub mod types;

pub use built_up::{built_up_areas, BuiltUp};
pub use country::{country_code_at, experimental_notice};
pub use error::{GeoError, OrthoFailure, OrthoFailureKind, Result};
pub use proj::{LocalPoint, LocalProjection};
pub use providers::{
    assign_catastro_building_uses, compose_ortho_mosaic, decode_ortho_image, default_geo_cache_dir,
    defensive_tower_height_m, detect_image_extension, host_of_url, load_builtin_manifests,
    load_manifests_from_dir, mdt_tile_request, parse_ascii_grid, parse_catastro_buildings,
    parse_catastro_gml, parse_catastro_gml_parts, parse_catastro_parcels_gml,
    parse_elevation_payload, parse_geotiff_grid, parse_mdt_tile, parse_overpass_json,
    parse_retry_after, plan_extent_m, plan_ortho_mosaic, quantize_bbox, quantized_bbox_tag,
    stitch_mdt_tiles, wgs84_to_lv95, CapabilityAttribution, CapabilityKind, CapabilitySpec,
    CatastroBuilding, CatastroParcel, CatastroPart, CatastroTileData, CatastroWfsClient, Clock,
    CoverageKind, CoverageSpec, CurlHttpTransport, DeclarativeElevationProvider,
    DeclarativeOrthoProvider, DegradedCopy, DegradedRetryLedger, DownloadedFile,
    ElevationDiskCache, EpsgCode, FetchOutcome,
    GeoProvider, GeoProviderRegistry, GlobalFallbackProvider, HostPermit, HostPolicy,
    HostScheduler, HttpMethod, HttpResponse, HttpTransport, IgnFranceProvider, IgnGridFormat,
    IgnMdtDataset, IgnWcsClient, LicenceSpec, MockHttpTransport, MockRequest, MosaicPlan,
    MosaicTile, NoopSleeper, OrthoDiskCache, OrthoGridFetch, OrthoMetricRect, OrthoMosaic,
    OrthoMosaicRequest, OrthoPhotoBatch, OrthoPhotoRequest, OrthoProvider, OrthoProviderRegistry,
    OrthoTilePhoto, OsmDiskCache, OverpassClient, PnoaTile, PnoaWmsClient, ProtocolKind,
    ProviderCatalog, ProviderManifest, QueryLimits, RasterCrs, RetryPolicy, Sleeper,
    SpainIgnProvider,
    SwisstopoProvider, SyntheticOsmGenerator, SystemClock, ThreadSleeper, TileTally,
    VectorProvider, VectorProviderRegistry, mdt_tile_coverage, stitch_elevation_tiles,
    CATASTRO_CP_WFS_BASE_URL, CATASTRO_WFS_BASE_URL, DEFAULT_OVERPASS_ENDPOINTS,
    IGN_MDT_NATIVE_PIXEL_DEG, IGN_MDT_REQUEST_MARGIN_DEG, IGN_MDT_REQUEST_SPAN_DEG,
    IGN_MDT_TILE_DEG, IGN_PNOA_WMS_BASE_URL, IGN_WCS_BASE_URL, ORTHO_FALLBACK_TILE_PX,
    ORTHO_MAX_ATTEMPTS, ORTHO_MAX_TEXTURE_SIDE, ORTHO_MISSING_TILE_RGB,
    ORTHO_SOURCE_FINEST_METERS_PER_PIXEL, ORTHO_TARGET_METERS_PER_PIXEL,
    ORTHO_TILE_FAR_METERS_PER_PIXEL, ORTHO_TILE_MAX_SIDE, ORTHO_TILE_MID_DISTANCE_M,
    ORTHO_TILE_MID_METERS_PER_PIXEL, ORTHO_TILE_NEAR_DISTANCE_M, ORTHO_TILE_NEAR_METERS_PER_PIXEL,
    ORTHO_TILE_PIXELS, PNOA_CACHE_TAG, PNOA_PROVIDER_NAME, TerrainPhotoBand,
    UNMAPPED_HISTORIC_HEIGHT_LIMIT_M, terrain_tile_texture_side,
};
pub use providers::{
    compose_ortho_from_grid, compose_ortho_rect_from_grid, local_rect_bounding_box,
    ortho_grid_columns, ortho_grid_level_for, ortho_grid_meters_per_pixel, ortho_grid_tile_at,
    ortho_grid_tiles_covering, OrthoGridImage, OrthoGridTile, ORTHO_GRID_MAX_LEVEL,
    ORTHO_GRID_MIN_LEVEL, ORTHO_GRID_TILE_PIXELS,
};
pub use types::{
    BoundingBox, BridgeStructure, BuildingFootprint, ElevationGrid, ElevationSample, GeoBBox,
    GeoPoint, GeoRaster, GridCell, HighwayKind, LandCoverKind, LandCoverZone, OfficialRoadField,
    OfficialRoadWayInfo, OsmData, OsmDataset, OsmNode, OsmTree, OsmTreeRow, OsmWall, OsmWaterway,
    ParkingLot, PavedOutline, RoadWay, SidewalkTag, Square, StreetLight, SurfaceType, TrafficSign,
    DEFAULT_CORRIDOR_CELL_SIZE_M,
};
