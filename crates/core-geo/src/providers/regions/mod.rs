// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 TerraCorsa Contributors

//! Offline regions: Geofabrik catalog, extract download with resume, and `.pbf` chunking into
//! grid cells that can be queried without a network connection.

pub mod catalog;
pub mod download;
pub mod store;

pub use catalog::{
    human_bytes, RegionCatalog, RegionGeometry, RegionInfo, RegionPolygon, RegionRing,
    RegionSuggestion, CATALOG_MAX_AGE, GEOFABRIK_INDEX_URL,
};
pub use download::{
    file_md5, looks_like_pbf, DownloadProgress, RegionDownloader,
};
pub use store::{
    format_unix_date, node_is_interesting, region_filter_signature, unix_now, way_is_interesting,
    CellId, ChunkOptions, ChunkStats, RegionState, RegionStatus, RegionStore, CELL_SIZE_DEG,
    INTERESTING_NODE_HIGHWAYS, REGION_FILTER_SIGNATURE, REGION_FILTER_VERSION,
};
