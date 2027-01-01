// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 TerraCorsa Contributors

//! Connectors for Spain high-precision public geospatial services:
//! - IGN España WCS (`MDT05` and `MDT25` elevation grids)
//! - IGN PNOA WMS (high-resolution orthophotos)
//! - Dirección General del Catastro INSPIRE WFS (building footprints and heights)

use std::collections::{BTreeMap, HashMap};
use std::io::Read;
use std::sync::atomic::{AtomicUsize, Ordering};
use std::sync::{Arc, Mutex};
use std::time::Duration;

use flate2::read::ZlibDecoder;
use rayon::prelude::*;
use serde::{Deserialize, Serialize};

use crate::error::{GeoError, OrthoFailure, OrthoFailureKind, Result};
use crate::proj::LocalProjection;
use crate::providers::cache::{
    detect_image_extension, DegradedRetryLedger, ElevationDiskCache, FetchOutcome, OrthoDiskCache,
    TileTally,
};
use crate::providers::europe_global::SpainIgnProvider;
use crate::providers::http::{CurlHttpTransport, HttpTransport};
use crate::providers::manifest::{load_builtin_manifests, CapabilityKind, CapabilitySpec};
use crate::providers::ortho::{
    compose_ortho_mosaic, decode_ortho_image, plan_ortho_mosaic, MosaicTile,
    ORTHO_FALLBACK_TILE_PX, ORTHO_MAX_TEXTURE_SIDE, ORTHO_TARGET_METERS_PER_PIXEL,
    ORTHO_TILE_PIXELS,
};
use crate::providers::ortho_grid::{
    compose_ortho_from_grid, compose_ortho_rect_from_grid, ortho_grid_tiles_covering,
    OrthoGridImage, OrthoGridTile, ORTHO_GRID_TILE_PIXELS,
};
use crate::providers::osm::{NoopSleeper, Sleeper, ThreadSleeper};
use crate::providers::scheduler::{parse_retry_after, HostPolicy, HostScheduler};
use crate::types::{BoundingBox, BuildingFootprint, ElevationGrid, GeoRaster};

/// IGN España INSPIRE WCS endpoint for the MDT05 digital terrain model.
pub const IGN_WCS_BASE_URL: &str = "https://servicios.idee.es/wcs-inspire/mdt";
/// IGN España INSPIRE PNOA WMS endpoint for orthophotos.
pub const IGN_PNOA_WMS_BASE_URL: &str = "https://www.ign.es/wms-inspire/pnoa-ma";
/// Dirección General del Catastro INSPIRE WFS endpoint for Buildings (`bu-ext2d:Building`).
pub const CATASTRO_WFS_BASE_URL: &str = "https://ovc.catastro.meh.es/INSPIRE/wfsBU.aspx";
/// Dirección General del Catastro INSPIRE WFS endpoint for Cadastral Parcels (`cp:CadastralParcel`).
pub const CATASTRO_CP_WFS_BASE_URL: &str = "https://ovc.catastro.meh.es/INSPIRE/wfsCP.aspx";

/// Name of the orthophoto provider as the user sees it in warnings and the activity log.
pub const PNOA_PROVIDER_NAME: &str = "IGN";

/// Tag of the PNOA inside the orthophoto cache keys.
pub const PNOA_CACHE_TAG: &str = "pnoa";

/// Terrain tiles composed per round: their global tiles are decoded together and dropped before
/// the next round, which keeps the decoded pixels of a big box bounded.
const ORTHO_COMPOSE_ROUND: usize = 12;

/// Tries per orthophoto request before giving up (the first one plus two retries).
pub const ORTHO_MAX_ATTEMPTS: u32 = 3;
/// How many mosaic or per-tile requests are made at once: two is gentle on the IGN and still
/// hides most of the latency of a stage with forty terrain tiles.
const ORTHO_MAX_PARALLEL_TILES: usize = 2;
/// Waits between retries: the IGN answers 502 for a few seconds when it is busy.
const ORTHO_RETRY_DELAYS: [Duration; 3] = [
    Duration::from_secs(1),
    Duration::from_secs(3),
    Duration::from_secs(6),
];

/// Side of one IGN terrain tile, in degrees. The WCS refuses any coverage wider or taller than
/// 4096 cells (`MAXSIZE=4096`), and a box of 18 km at 5 m already needs about 3 700 columns, so
/// boxes are cut into tiles of about 1 110 × 1 110 cells at MDT05. The tiles sit on a lattice
/// anchored at 0°, so one tile is the same request whichever box asks for it: a moved box reuses
/// the tiles it already has on disk.
pub const IGN_MDT_TILE_DEG: f64 = 0.05;
/// The native sample of the IGN MDT coverages, in degrees. The WCS gives every request
/// `round(span × 22200)` cells, so the coverage is cut at exactly 1/22200° — about 5.0 m from
/// north to south and 3.8 m from west to east at these latitudes (measured against the service;
/// all its answers fit this step: 0.0100° → 222 cells, 0.0500° → 1 110, 0.0502° → 1 114,
/// 0.0504° → 1 119, 0.0600° → 1 332).
pub const IGN_MDT_NATIVE_PIXEL_DEG: f64 = 1.0 / 22_200.0;
/// Degrees each tile asks past each of its own edges. Every request is re-gridded by the server on
/// a lattice anchored at the north-west corner it was asked for, with a cell of
/// `span / round(span / native)`, so two tiles only hold the very same samples where they overlap
/// when their request spans a whole number of native cells and their corners are the same whole
/// number of cells apart. A span of 0.06° is 1 332 native cells and tiles sit 1 110 cells apart,
/// so every tile shares one lattice with its neighbours and the shared samples agree bit for bit.
/// This margin is 111 native cells on each side, which is the overlap the stitch checks.
pub const IGN_MDT_REQUEST_MARGIN_DEG: f64 = 0.005;
/// Degrees a tile asks for: its own side plus the margin on both sides.
pub const IGN_MDT_REQUEST_SPAN_DEG: f64 = IGN_MDT_TILE_DEG + 2.0 * IGN_MDT_REQUEST_MARGIN_DEG;
/// Largest disagreement, in meters, allowed between two tiles on the cells they share. Tiles on
/// the shared lattice hold the same samples, so this only has to absorb the last bits of the
/// interpolation; a larger gap means the tiles do not describe the same ground.
pub const IGN_MDT_SEAM_TOLERANCE_M: f64 = 2.0;
/// Meters of margin kept around the requested box when the stitched grid is cut to it.
pub const IGN_MDT_CROP_MARGIN_M: f64 = 200.0;
/// Most tiles one box may need: a brake for a box the size of a province, not a memory budget.
/// The stitch holds every tile and the grid at once, about 12 MB per tile at MDT05, so the 100
/// tiles of a 45 × 55 km box take some 1.2 GB, which a machine that runs the simulator has. A
/// 40 km rally stage running diagonally needs 30 however tight its box is; the old limit of 24
/// refused it and the build fell back to the worldwide DEM, a cell of about 100 m that turned the
/// road into ramps at the grade limit.
pub const IGN_MDT_MAX_TILES: usize = 100;
/// Tiles requested at once: two keeps the load on the IGN gentle and still hides most latency.
const IGN_MDT_PARALLEL_TILES: usize = 2;
/// Tries per tile: the first request plus two retries.
pub const IGN_MDT_TILE_ATTEMPTS: u32 = 3;
/// Waits before the first and the second retry of a tile.
const IGN_MDT_RETRY_DELAYS: [Duration; 2] = [Duration::from_secs(1), Duration::from_secs(3)];

/// IGN MDT dataset resolution selector.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum IgnMdtDataset {
    /// 5m grid spacing (`Elevacion4258_5`)
    Mdt05,
    /// 25m grid spacing (`Elevacion4258_25`): the mountains around the box, a twentieth of the
    /// download.
    Mdt25,
}

impl IgnMdtDataset {
    pub fn coverage_id(self) -> &'static str {
        match self {
            Self::Mdt05 => "Elevacion4258_5",
            Self::Mdt25 => "Elevacion4258_25",
        }
    }

    /// Short tag for disk-cache keys (never shown to the user).
    pub fn cache_tag(self) -> &'static str {
        match self {
            // `mdt05` alone was the GeoTIFF of older releases, with its heights in whole metres.
            Self::Mdt05 => "mdt05_mm",
            Self::Mdt25 => "mdt25_mm",
        }
    }

    pub fn nominal_resolution_m(self) -> f64 {
        match self {
            Self::Mdt05 => 5.0,
            Self::Mdt25 => 25.0,
        }
    }

    /// Largest gap two neighbouring tiles may show where they overlap (m). The service resamples
    /// each answer from its own corner, and half a 25 m cell on a cliff is a lot of height.
    fn seam_tolerance_m(self) -> f64 {
        match self {
            Self::Mdt05 => IGN_MDT_SEAM_TOLERANCE_M,
            Self::Mdt25 => 60.0,
        }
    }
}

/// Output raster encoding requested from IGN WCS.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum IgnGridFormat {
    /// 16-bit integers: the service rounds every height to the whole metre, which turns a gentle
    /// road into a staircase. Never ask a build's terrain in it.
    GeoTiff,
    /// The same grid with three decimals.
    AsciiGrid,
}

impl IgnGridFormat {
    pub fn mime_type(self) -> &'static str {
        match self {
            Self::GeoTiff => "image/tiff",
            Self::AsciiGrid => "application/asc",
        }
    }
}

/// Coordinate interpretation for parsed raster origins & spacings.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RasterCrs {
    /// Origin/spacing in WGS84 / ETRS89 decimal degrees (`lon`, `lat`).
    GeographicDegrees,
    /// Origin/spacing already expressed in local meters (`x`, `z`).
    LocalMeters,
}

fn spain_manifest_capability(kind: CapabilityKind) -> Option<CapabilitySpec> {
    load_builtin_manifests()
        .ok()?
        .into_iter()
        .find(|m| m.id == "spain-ign")
        .and_then(|m| m.capability(kind).cloned())
}

fn build_client_scheduler(
    cap: Option<&CapabilitySpec>,
    fallback_url: &str,
    sleeper: Arc<dyn Sleeper>,
) -> Arc<HostScheduler> {
    let scheduler = HostScheduler::with_sleeper(sleeper);
    if let Some(cap) = cap {
        scheduler.register_url_policy(&cap.url, HostPolicy::from_capability(cap));
    } else {
        scheduler.register_url_policy(fallback_url, HostPolicy::default());
    }
    Arc::new(scheduler)
}

/// Client for IGN España INSPIRE WCS (`https://servicios.idee.es/wcs-inspire/mdt`).
pub struct IgnWcsClient {
    pub base_url: String,
    transport: Arc<dyn HttpTransport>,
    cache: Option<ElevationDiskCache>,
    sleeper: Arc<dyn Sleeper>,
    scheduler: Arc<HostScheduler>,
    parallel_tiles: usize,
    tile_attempts: u32,
}

impl IgnWcsClient {
    pub fn new() -> Self {
        let base_url = spain_manifest_capability(CapabilityKind::Elevation)
            .map(|c| c.url)
            .unwrap_or_else(|| IGN_WCS_BASE_URL.to_string());
        Self::with_transport_and_cache(
            base_url,
            Arc::new(CurlHttpTransport {
                connect_timeout: Duration::from_secs(5),
                max_time: Duration::from_secs(12),
                ..CurlHttpTransport::default()
            }),
            Some(ElevationDiskCache::default()),
        )
    }

    pub fn with_transport(base_url: impl Into<String>, transport: Arc<dyn HttpTransport>) -> Self {
        Self::with_transport_and_cache(base_url, transport, None)
    }

    pub fn with_transport_and_cache(
        base_url: impl Into<String>,
        transport: Arc<dyn HttpTransport>,
        cache: Option<ElevationDiskCache>,
    ) -> Self {
        let base_url = base_url.into();
        let cap = spain_manifest_capability(CapabilityKind::Elevation);
        let parallel_tiles = cap
            .as_ref()
            .and_then(|c| c.concurrency)
            .map(|c| c.max(1) as usize)
            .unwrap_or(IGN_MDT_PARALLEL_TILES);
        let tile_attempts = cap
            .as_ref()
            .and_then(|c| c.max_attempts)
            .map(|a| a.max(1))
            .unwrap_or(IGN_MDT_TILE_ATTEMPTS);
        let sleeper: Arc<dyn Sleeper> = Arc::new(ThreadSleeper);
        let scheduler = build_client_scheduler(cap.as_ref(), &base_url, Arc::clone(&sleeper));
        Self {
            base_url,
            transport,
            cache,
            sleeper,
            scheduler,
            parallel_tiles,
            tile_attempts,
        }
    }

    /// Replaces the wait between retries so tests never sleep for real.
    pub fn with_sleeper(mut self, sleeper: Arc<dyn Sleeper>) -> Self {
        let cap = spain_manifest_capability(CapabilityKind::Elevation);
        self.scheduler = build_client_scheduler(cap.as_ref(), &self.base_url, Arc::new(NoopSleeper));
        self.sleeper = sleeper;
        self
    }

    /// Replaces how many times a tile is asked before giving up. One attempt is what a lookup
    /// that cannot reach the network wants: the second and third would only repeat the failure.
    pub fn with_tile_attempts(mut self, attempts: u32) -> Self {
        self.tile_attempts = attempts.max(1);
        self
    }

    /// Attaches a shared [`HostScheduler`] so host rate limits are shared across providers.
    pub fn with_scheduler(mut self, scheduler: Arc<HostScheduler>) -> Self {
        self.scheduler = scheduler;
        self
    }

    /// Builds a WCS 2.0.1 `GetCoverage` request URL for the given bounding box and dataset.
    pub fn build_get_coverage_url(
        &self,
        bbox: &BoundingBox,
        dataset: IgnMdtDataset,
        format: IgnGridFormat,
    ) -> String {
        format!(
            "{}?SERVICE=WCS&VERSION=2.0.1&REQUEST=GetCoverage&COVERAGEID={}&SUBSET=Long({:.6},{:.6})&SUBSET=Lat({:.6},{:.6})&FORMAT={}",
            self.base_url.trim_end_matches('?'),
            urlencoding::encode(dataset.coverage_id()),
            bbox.min_lon,
            bbox.max_lon,
            bbox.min_lat,
            bbox.max_lat,
            urlencoding::encode(format.mime_type())
        )
    }

    /// Fetches the IGN elevation for `bbox` as lattice tiles (see [`IGN_MDT_TILE_DEG`]), each with
    /// its own disk-cache entry, and stitches them into one grid. A tile that still fails after its
    /// retries fails the whole fetch: a hole in the terrain must never look like terrain.
    /// `cache_hit` is true only when every tile came from disk.
    pub fn fetch_elevation_cached(
        &self,
        bbox: &BoundingBox,
        proj: &LocalProjection,
        dataset: IgnMdtDataset,
        format: IgnGridFormat,
    ) -> Result<FetchOutcome<ElevationGrid>> {
        let tiles = mdt_lattice_tiles(bbox)?;
        let total = tiles.len();
        let slots: Mutex<Vec<Option<std::result::Result<TileDone, TileFailure>>>> =
            Mutex::new((0..total).map(|_| None).collect());
        let next = AtomicUsize::new(0);
        let workers = total.min(self.parallel_tiles.max(1));

        std::thread::scope(|scope| {
            for _ in 0..workers {
                scope.spawn(|| loop {
                    let index = next.fetch_add(1, Ordering::SeqCst);
                    if index >= total {
                        break;
                    }
                    let done = self.fetch_tile_with_retries(&tiles[index], dataset, format);
                    if let Ok(mut guard) = slots.lock() {
                        guard[index] = Some(done);
                    }
                });
            }
        });

        let slots = slots
            .into_inner()
            .unwrap_or_else(|poisoned| poisoned.into_inner());
        let mut rasters = Vec::with_capacity(total);
        let mut tally = TileTally {
            total: total as u32,
            ..TileTally::default()
        };
        let mut failures: Vec<TileFailure> = Vec::new();
        for slot in slots {
            match slot {
                Some(Ok(done)) => {
                    tally.cached += u32::from(done.cached);
                    tally.retries += done.retries;
                    rasters.push(done.raster);
                }
                Some(Err(failure)) => failures.push(failure),
                None => failures.push(TileFailure::not_requested()),
            }
        }
        if let Some(first) = failures.first() {
            return Err(GeoError::HttpError {
                status: first.status,
                url: first.url.clone(),
                message: format!(
                    "{} de {} teselas sin respuesta válida tras {} intentos; primera: {}",
                    failures.len(),
                    total,
                    first.attempts,
                    first.message
                ),
            });
        }

        // The tiles cover whole lattice cells; the grid is cut to the box plus a small margin.
        let margin_deg_lat = IGN_MDT_CROP_MARGIN_M / 111_000.0;
        let margin_deg_lon =
            IGN_MDT_CROP_MARGIN_M / (111_320.0 * bbox.center().0.to_radians().cos());
        let asked = BoundingBox::new(
            bbox.min_lat - margin_deg_lat,
            bbox.min_lon - margin_deg_lon,
            bbox.max_lat + margin_deg_lat,
            bbox.max_lon + margin_deg_lon,
        )?;
        let (grid, seam_max_m) =
            stitch_mdt_tiles(&rasters, proj, &asked, dataset.seam_tolerance_m())?;
        tally.seam_max_m = seam_max_m;
        Ok(FetchOutcome {
            data: grid,
            cache_hit: tally.cached as usize == total,
            source: format!("{total} teselas WCS {}", dataset.coverage_id()),
            tiles: Some(tally),
        })
    }

    /// One tile: its disk-cache entry if it has one, otherwise the network with up to
    /// [`IGN_MDT_TILE_ATTEMPTS`] tries.
    fn fetch_tile_with_retries(
        &self,
        tile: &BoundingBox,
        dataset: IgnMdtDataset,
        format: IgnGridFormat,
    ) -> std::result::Result<TileDone, TileFailure> {
        let key = mdt_tile_cache_key(dataset, tile);
        if let Some(cache) = &self.cache {
            if let Some(raster) = cache.get_raster(&key) {
                return Ok(TileDone {
                    raster,
                    cached: true,
                    retries: 0,
                });
            }
        }
        let mut failure = TileFailure::not_requested();
        let max_attempts = self.tile_attempts.max(1);
        for attempt in 0..max_attempts {
            if attempt > 0 {
                let idx = ((attempt - 1) as usize).min(IGN_MDT_RETRY_DELAYS.len() - 1);
                self.sleeper.sleep(IGN_MDT_RETRY_DELAYS[idx]);
            }
            match self.fetch_tile_network(tile, dataset, format, &key) {
                Ok(raster) => {
                    return Ok(TileDone {
                        raster,
                        cached: false,
                        retries: attempt,
                    })
                }
                Err(error) => failure = TileFailure::from_error(&error, attempt + 1),
            }
        }
        Err(failure)
    }

    /// One WCS request for a tile: the tile plus [`IGN_MDT_REQUEST_MARGIN_DEG`] on every side, and
    /// the answer cached under the tile's own key.
    fn fetch_tile_network(
        &self,
        tile: &BoundingBox,
        dataset: IgnMdtDataset,
        format: IgnGridFormat,
        key: &str,
    ) -> Result<GeoRaster> {
        let request = mdt_tile_request(tile)?;
        let url = self.build_get_coverage_url(&request, dataset, format);
        let resp = {
            let _permit = self.scheduler.acquire(&url);
            self.transport.get(&url)?
        };
        if resp.status == 429 {
            let delay = parse_retry_after(resp.header("retry-after"));
            self.scheduler.record_rate_limit_backoff(&url, delay);
            self.sleeper.sleep(delay);
        }
        if !(200..300).contains(&resp.status) {
            return Err(GeoError::HttpError {
                status: Some(resp.status),
                url,
                message: describe_ign_error_body(&resp.body),
            });
        }
        let raster = parse_mdt_tile(&resp.body)?;
        if let Some(cache) = &self.cache {
            let _ = cache.put_raster(key, &raster);
        }
        Ok(raster)
    }

    /// Fetches and parses an IGN MDT05 elevation grid.
    /// Automatically detects GeoTIFF (`II`/`MM` magic) or Esri ASCII Grid responses.
    pub fn fetch_elevation(
        &self,
        bbox: &BoundingBox,
        proj: &LocalProjection,
        dataset: IgnMdtDataset,
        format: IgnGridFormat,
    ) -> Result<ElevationGrid> {
        self.fetch_elevation_cached(bbox, proj, dataset, format)
            .map(|o| o.data)
    }
}

impl Default for IgnWcsClient {
    fn default() -> Self {
        Self::new()
    }
}

/// A tile that came back, from the disk cache or from the network.
struct TileDone {
    raster: GeoRaster,
    cached: bool,
    retries: u32,
}

/// A tile that failed after all its tries, with what the last answer said.
struct TileFailure {
    url: String,
    status: Option<u16>,
    message: String,
    attempts: u32,
}

impl TileFailure {
    fn from_error(error: &GeoError, attempts: u32) -> Self {
        match error {
            GeoError::HttpError {
                status,
                url,
                message,
            } => Self {
                url: url.clone(),
                status: *status,
                message: message.clone(),
                attempts,
            },
            other => Self {
                url: String::new(),
                status: None,
                message: other.to_string(),
                attempts,
            },
        }
    }

    fn not_requested() -> Self {
        Self {
            url: String::new(),
            status: None,
            message: "la tesela no llegó a pedirse".to_string(),
            attempts: 0,
        }
    }
}

/// The readable part of an IGN error answer: the text inside `ExceptionText` when there is one
/// (the WCS wraps its errors in XML), else the whole body, with whitespace collapsed and cut short.
fn describe_ign_error_body(body: &[u8]) -> String {
    let text = String::from_utf8_lossy(body);
    let marker = "ExceptionText>";
    let inner = text
        .find(marker)
        .map(|start| &text[start + marker.len()..])
        .and_then(|rest| rest.find("</").map(|end| &rest[..end]))
        .unwrap_or(&text);
    let collapsed = inner.split_whitespace().collect::<Vec<_>>().join(" ");
    if collapsed.chars().count() > 240 {
        let cut: String = collapsed.chars().take(240).collect();
        format!("{cut}…")
    } else {
        collapsed
    }
}

/// Lattice tiles of [`IGN_MDT_TILE_DEG`] that cover `bbox`, north-west first. Their edges fall on
/// multiples of the step, so the same tile is the same request whichever box asks for it.
pub fn mdt_lattice_tiles(bbox: &BoundingBox) -> Result<Vec<BoundingBox>> {
    // The 1e-9 keeps an edge that lies exactly on the lattice from adding a tile to its far side.
    let step = IGN_MDT_TILE_DEG;
    let first_col = ((bbox.min_lon / step) + 1e-9).floor() as i64;
    let last_col = (((bbox.max_lon / step) - 1e-9).ceil() as i64).max(first_col + 1);
    let first_row = ((bbox.min_lat / step) + 1e-9).floor() as i64;
    let last_row = (((bbox.max_lat / step) - 1e-9).ceil() as i64).max(first_row + 1);
    let count = (last_col - first_col) * (last_row - first_row);
    if count as usize > IGN_MDT_MAX_TILES {
        return Err(GeoError::UnsupportedRegion(format!(
            "bounding box needs {count} IGN terrain tiles; the limit is {IGN_MDT_MAX_TILES}"
        )));
    }
    let mut tiles = Vec::with_capacity(count as usize);
    for row in (first_row..last_row).rev() {
        for col in first_col..last_col {
            tiles.push(BoundingBox::new(
                row as f64 * step,
                col as f64 * step,
                (row + 1) as f64 * step,
                (col + 1) as f64 * step,
            )?);
        }
    }
    Ok(tiles)
}

/// The box one lattice tile asks the WCS for: the tile itself plus [`IGN_MDT_REQUEST_MARGIN_DEG`]
/// on every side, which puts every request on the same native-cell lattice (see
/// [`IGN_MDT_REQUEST_SPAN_DEG`]).
pub fn mdt_tile_request(tile: &BoundingBox) -> Result<BoundingBox> {
    BoundingBox::new(
        tile.min_lat - IGN_MDT_REQUEST_MARGIN_DEG,
        tile.min_lon - IGN_MDT_REQUEST_MARGIN_DEG,
        tile.max_lat + IGN_MDT_REQUEST_MARGIN_DEG,
        tile.max_lon + IGN_MDT_REQUEST_MARGIN_DEG,
    )
}

/// Disk-cache key of one lattice tile at one dataset. The request span is in the key, so a change
/// of tile size or of the margin never reads tiles cut another way: these entries hold the raster
/// in degrees, while the keys of older releases held it in local meters.
pub fn mdt_tile_cache_key(dataset: IgnMdtDataset, tile: &BoundingBox) -> String {
    let tag = format!(
        "{}_s{:03}",
        dataset.cache_tag(),
        (IGN_MDT_REQUEST_SPAN_DEG * 1000.0).round() as u32
    );
    ElevationDiskCache::cache_key("spain_ign", &tag, tile)
}

/// How many lattice tiles `bbox` needs for `dataset` and how many are already on disk.
pub fn mdt_tile_coverage(
    bbox: &BoundingBox,
    dataset: IgnMdtDataset,
    cache: &ElevationDiskCache,
) -> Result<(u32, u32)> {
    let tiles = mdt_lattice_tiles(bbox)?;
    let cached = tiles
        .iter()
        .filter(|tile| cache.path_for(&mdt_tile_cache_key(dataset, tile)).is_file())
        .count();
    Ok((tiles.len() as u32, cached as u32))
}

/// Index range of the nodes of an axis (`count` nodes starting at `origin`, `step` apart) that
/// fall inside `[lo, hi]`.
fn node_range(origin: f64, step: f64, count: usize, lo: f64, hi: f64) -> std::ops::Range<usize> {
    let first = (((lo - origin) / step) - 1e-6).ceil().max(0.0) as usize;
    let last = ((((hi - origin) / step) + 1e-6).floor() + 1.0).max(0.0) as usize;
    first.min(count)..last.min(count)
}

/// Keeps the nodes of `grid` that fall inside `bounds` (`[min_x, min_z, max_x, max_z]` in local
/// meters), with the same cell size. Fails when the bounds leave fewer than two nodes per axis.
pub fn crop_elevation_grid(grid: &ElevationGrid, bounds: [f64; 4]) -> Result<ElevationGrid> {
    let [x0, z0, x1, z1] = bounds;
    let col0 = ((x0 - grid.origin_x) / grid.cell_size_x).floor().max(0.0) as usize;
    let row0 = ((z0 - grid.origin_z) / grid.cell_size_z).floor().max(0.0) as usize;
    let col1 =
        (((x1 - grid.origin_x) / grid.cell_size_x).ceil().max(0.0) as usize).min(grid.width - 1);
    let row1 =
        (((z1 - grid.origin_z) / grid.cell_size_z).ceil().max(0.0) as usize).min(grid.height - 1);
    if col1 <= col0 || row1 <= row0 {
        return Err(GeoError::InvalidGrid(
            "the crop bounds leave fewer than two nodes".into(),
        ));
    }
    let width = col1 - col0 + 1;
    let height = row1 - row0 + 1;
    let mut values = Vec::with_capacity(width * height);
    for row in row0..=row1 {
        let start = row * grid.width + col0;
        values.extend_from_slice(&grid.elevations[start..start + width]);
    }
    ElevationGrid::new(
        width,
        height,
        grid.origin_x + col0 as f64 * grid.cell_size_x,
        grid.origin_z + row0 as f64 * grid.cell_size_z,
        grid.cell_size_x,
        grid.cell_size_z,
        values,
        grid.no_data_value,
    )
}

/// Stitches neighbouring tiles of one terrain into a single grid without a seam. The output has
/// the first tile's cell size; each node takes the value of the first tile that covers it. Where
/// two tiles share cells, every shared node of one is compared with the other, and the largest
/// gap is returned with the grid. A gap above `tolerance_m` is an error: the tiles do not agree.
pub fn stitch_elevation_tiles(
    tiles: &[ElevationGrid],
    tolerance_m: f64,
) -> Result<(ElevationGrid, f64)> {
    let first = tiles
        .first()
        .ok_or_else(|| GeoError::InvalidGrid("no elevation tiles to stitch".into()))?;
    let (dx, dz) = (first.cell_size_x, first.cell_size_z);

    let mut min_x = f64::INFINITY;
    let mut min_z = f64::INFINITY;
    let mut max_x = f64::NEG_INFINITY;
    let mut max_z = f64::NEG_INFINITY;
    for tile in tiles {
        let [x0, z0, x1, z1] = tile.bounds_local();
        min_x = min_x.min(x0);
        min_z = min_z.min(z0);
        max_x = max_x.max(x1);
        max_z = max_z.max(z1);
    }
    let width = ((max_x - min_x) / dx).round() as usize + 1;
    let height = ((max_z - min_z) / dz).round() as usize + 1;

    // Seams: every shared node of `a` against `b` (both ways), restricted to the overlap.
    let mut seam_max_m = 0.0_f64;
    for (ia, a) in tiles.iter().enumerate() {
        for (ib, b) in tiles.iter().enumerate() {
            if ia == ib {
                continue;
            }
            let [ax0, az0, ax1, az1] = a.bounds_local();
            let [bx0, bz0, bx1, bz1] = b.bounds_local();
            let lo_x = ax0.max(bx0);
            let hi_x = ax1.min(bx1);
            let lo_z = az0.max(bz0);
            let hi_z = az1.min(bz1);
            if lo_x > hi_x || lo_z > hi_z {
                continue;
            }
            let cols = node_range(a.origin_x, a.cell_size_x, a.width, lo_x, hi_x);
            let rows = node_range(a.origin_z, a.cell_size_z, a.height, lo_z, hi_z);
            for row in rows {
                for col in cols.clone() {
                    let Some(value) = a.get(col, row) else {
                        continue;
                    };
                    let x = a.origin_x + col as f64 * a.cell_size_x;
                    let z = a.origin_z + row as f64 * a.cell_size_z;
                    let gap = (f64::from(value) - f64::from(b.sample(x, z))).abs();
                    seam_max_m = seam_max_m.max(gap);
                }
            }
        }
    }
    if seam_max_m > tolerance_m {
        return Err(GeoError::InvalidGrid(format!(
            "las teselas del MDT no coinciden en el borde: {seam_max_m:.2} m de diferencia"
        )));
    }

    // Each tile's grid is laid out in its own local axes, and the projection rotates slightly
    // with grid convergence, so a corner node can sit a little outside every tile's exact
    // extent. The first pass takes exact coverage; the second takes what is left from the tiles
    // at most two cells out (the sample clamps at their edges).
    let mut elevations = vec![f32::NAN; width * height];
    for slack_cells in [0.5, 2.0] {
        for tile in tiles {
            let [x0, z0, x1, z1] = tile.bounds_local();
            let sx = slack_cells * tile.cell_size_x;
            let sz = slack_cells * tile.cell_size_z;
            let cols = node_range(min_x, dx, width, x0 - sx, x1 + sx);
            let rows = node_range(min_z, dz, height, z0 - sz, z1 + sz);
            for row in rows {
                let z = min_z + row as f64 * dz;
                for col in cols.clone() {
                    let slot = &mut elevations[row * width + col];
                    if slot.is_nan() {
                        let x = min_x + col as f64 * dx;
                        *slot = tile.sample(x, z);
                    }
                }
            }
        }
    }
    if let Some(hole) = elevations.iter().position(|v| v.is_nan()) {
        return Err(GeoError::InvalidGrid(format!(
            "no tile covers node {} of the stitched grid",
            hole
        )));
    }

    let grid = ElevationGrid::new(width, height, min_x, min_z, dx, dz, elevations, None)?;
    Ok((grid, seam_max_m))
}

/// Stitches neighbouring tiles into one grid in local meters over `bounds`, without a seam.
///
/// The tiles are georeferenced in degrees and the grid in meters, and the projection turns one into
/// the other with a scale that changes with latitude and a rotation of a few milliradians (grid
/// convergence). Converting each tile to local meters on its own — what reading a tile into a
/// local grid amounts to — leaves neighbouring tiles a couple of meters apart at the far end of a
/// 5 km tile, which is several meters of height on a slope. So every output node is unprojected to
/// the ground position it really stands on and read from the tile that covers it.
///
/// The grid covers what `bounds` and the tiles have in common, cut to the local box that lies
/// inside both: a lon/lat box is a rectangle rotated in local meters, so its edges decide the
/// edges of the grid.
///
/// Where two tiles cover the same node their samples are compared, and the largest gap comes back
/// with the grid. Tiles asked as [`IGN_MDT_REQUEST_SPAN_DEG`] hold the same samples on the same
/// lattice, so the gap is only the last bits of the interpolation; anything above `tolerance_m`
/// means the tiles do not describe the same ground and the stitch fails instead of hiding it.
pub fn stitch_mdt_tiles(
    tiles: &[GeoRaster],
    proj: &LocalProjection,
    bounds: &BoundingBox,
    tolerance_m: f64,
) -> Result<(ElevationGrid, f64)> {
    let first = tiles
        .first()
        .ok_or_else(|| GeoError::InvalidGrid("no hay teselas del MDT que coser".into()))?;

    let seam_max_m = mdt_seam_gap_m(tiles);
    if seam_max_m > tolerance_m {
        return Err(GeoError::InvalidGrid(format!(
            "las teselas del MDT no coinciden en el borde: {seam_max_m:.2} m de diferencia"
        )));
    }

    // What the caller asked for and what the tiles hold, in degrees.
    let (mut min_lat, mut min_lon) = (f64::INFINITY, f64::INFINITY);
    let (mut max_lat, mut max_lon) = (f64::NEG_INFINITY, f64::NEG_INFINITY);
    for tile in tiles {
        let [s, w, n, e] = tile.cell_bounds_degrees();
        min_lat = min_lat.min(s);
        min_lon = min_lon.min(w);
        max_lat = max_lat.max(n);
        max_lon = max_lon.max(e);
    }
    let covered = BoundingBox::new(
        bounds.min_lat.max(min_lat),
        bounds.min_lon.max(min_lon),
        bounds.max_lat.min(max_lat),
        bounds.max_lon.min(max_lon),
    )?;

    // Cell size in meters where the box is: the tiles' geographic cell, projected at its middle.
    let [x0, z0, x1, z1] = inner_local_rect(&covered, proj);
    let (mid_lat, mid_lon) = proj.unproject((x0 + x1) / 2.0, (z0 + z1) / 2.0);
    let [cx, cz] = proj.project(mid_lat, mid_lon);
    let [ex, _] = proj.project(mid_lat, mid_lon + first.d_lon);
    let [_, sz] = proj.project(mid_lat - first.d_lat, mid_lon);
    let dx = (ex - cx).abs().max(0.01);
    let dz = (sz - cz).abs().max(0.01);
    // Rounded down: the lattice must not reach past the box it was cut for.
    let width = (((x1 - x0) / dx).floor().max(0.0) as usize) + 1;
    let height = (((z1 - z0) / dz).floor().max(0.0) as usize) + 1;

    let mut elevations = vec![f32::NAN; width * height];
    for tile in tiles {
        let [s, w, n, e] = tile.cell_bounds_degrees();
        let [tx0, tz0] = proj.project(n, w);
        let [tx1, tz1] = proj.project(s, e);
        // Two cells of slack: the projection rotates the tile's box a little, so its corners are
        // not the outermost nodes of the lattice it covers.
        let cols = lattice_range(x0, dx, width, tx0, tx1, 2.0);
        let rows = lattice_range(z0, dz, height, tz0, tz1, 2.0);
        for row in rows {
            let z = z0 + row as f64 * dz;
            for col in cols.clone() {
                if !elevations[row * width + col].is_nan() {
                    continue;
                }
                let x = x0 + col as f64 * dx;
                let (lat, lon) = proj.unproject(x, z);
                // No containment test here: `sample` already refuses anything more than half a
                // cell outside a tile, which is the only slack the stitch is allowed to use.
                if let Some(value) = tile.sample(lat, lon) {
                    elevations[row * width + col] = value;
                }
            }
        }
    }

    // The tiles may not reach the outermost nodes (a box on the edge of the coverage asks for a
    // margin that no tile holds); keep the rectangle they do cover, but never a hole inside it.
    let (mut min_col, mut max_col, mut min_row, mut max_row) = (width, 0, height, 0);
    for row in 0..height {
        for col in 0..width {
            if !elevations[row * width + col].is_nan() {
                min_col = min_col.min(col);
                max_col = max_col.max(col);
                min_row = min_row.min(row);
                max_row = max_row.max(row);
            }
        }
    }
    if min_col > max_col {
        return Err(GeoError::InvalidGrid(
            "ninguna tesela del MDT cubre la caja pedida".into(),
        ));
    }
    for row in min_row..=max_row {
        for col in min_col..=max_col {
            if elevations[row * width + col].is_nan() {
                let x = x0 + col as f64 * dx;
                let z = z0 + row as f64 * dz;
                let (lat, lon) = proj.unproject(x, z);
                return Err(GeoError::InvalidGrid(format!(
                    "ninguna tesela del MDT cubre el nodo ({col}, {row}) ({lat:.6}, {lon:.6}) de la rejilla cosida"
                )));
            }
        }
    }

    let cropped_width = max_col - min_col + 1;
    let cropped_height = max_row - min_row + 1;
    let mut cropped = Vec::with_capacity(cropped_width * cropped_height);
    for row in min_row..=max_row {
        let start = row * width + min_col;
        cropped.extend_from_slice(&elevations[start..start + cropped_width]);
    }
    let grid = ElevationGrid::new(
        cropped_width,
        cropped_height,
        x0 + min_col as f64 * dx,
        z0 + min_row as f64 * dz,
        dx,
        dz,
        cropped,
        None,
    )?;
    Ok((grid, seam_max_m))
}

/// The largest axis-aligned box in local meters that lies inside `bbox`.
///
/// A lon/lat box is a rectangle rotated in local meters by the grid convergence, and its edges are
/// curved by a few metres over kilometres (the projection's `(λ - λ₀)²` term), so the inner edges
/// come from walking them rather than from their corners alone.
fn inner_local_rect(bbox: &BoundingBox, proj: &LocalProjection) -> [f64; 4] {
    const SAMPLES: usize = 33;
    let (mut x0, mut z0) = (f64::NEG_INFINITY, f64::NEG_INFINITY);
    let (mut x1, mut z1) = (f64::INFINITY, f64::INFINITY);
    for i in 0..SAMPLES {
        let t = i as f64 / (SAMPLES - 1) as f64;
        let lon = bbox.min_lon + t * (bbox.max_lon - bbox.min_lon);
        let lat = bbox.min_lat + t * (bbox.max_lat - bbox.min_lat);
        let [west_x, _] = proj.project(lat, bbox.min_lon);
        let [east_x, _] = proj.project(lat, bbox.max_lon);
        let [_, north_z] = proj.project(bbox.max_lat, lon);
        let [_, south_z] = proj.project(bbox.min_lat, lon);
        x0 = x0.max(west_x);
        x1 = x1.min(east_x);
        z0 = z0.max(north_z);
        z1 = z1.min(south_z);
    }
    [x0, z0, x1, z1]
}

/// Largest disagreement, in meters, between two tiles on the nodes they both hold.
fn mdt_seam_gap_m(tiles: &[GeoRaster]) -> f64 {
    let mut gap = 0.0_f64;
    for (ia, a) in tiles.iter().enumerate() {
        let [a_min_lat, a_min_lon, a_max_lat, a_max_lon] = a.node_bounds_degrees();
        for (ib, b) in tiles.iter().enumerate() {
            if ia == ib {
                continue;
            }
            let [b_min_lat, b_min_lon, b_max_lat, b_max_lon] = b.node_bounds_degrees();
            let lat0 = a_min_lat.max(b_min_lat);
            let lat1 = a_max_lat.min(b_max_lat);
            let lon0 = a_min_lon.max(b_min_lon);
            let lon1 = a_max_lon.min(b_max_lon);
            if lat0 > lat1 || lon0 > lon1 {
                continue;
            }
            let Some((cols, rows)) = a.node_range(lat0, lat1, lon0, lon1) else {
                continue;
            };
            for row in rows {
                for col in cols.clone() {
                    let Some(a_value) = a.value(col, row) else {
                        continue;
                    };
                    let (lat, lon) = a.node_degrees(col, row);
                    let Some(b_value) = b.sample(lat, lon) else {
                        continue;
                    };
                    gap = gap.max((f64::from(a_value) - f64::from(b_value)).abs());
                }
            }
        }
    }
    gap
}

/// Node indices of one output axis (`count` nodes from `origin`, `step` apart) that can hold a
/// point between `lo` and `hi` meters, with `slack_cells` of margin at each end.
fn lattice_range(
    origin: f64,
    step: f64,
    count: usize,
    lo: f64,
    hi: f64,
    slack_cells: f64,
) -> std::ops::Range<usize> {
    let (lo, hi) = if lo <= hi { (lo, hi) } else { (hi, lo) };
    let first = (((lo - origin) / step) - slack_cells).floor().max(0.0) as usize;
    let last = ((((hi - origin) / step) + slack_cells).ceil() + 1.0).max(0.0) as usize;
    first.min(count)..last.min(count)
}

/// Parses either an uncompressed GeoTIFF or an Esri ASCII Grid into an [`ElevationGrid`].
pub fn parse_elevation_payload(
    bytes: &[u8],
    proj: &LocalProjection,
    crs: RasterCrs,
) -> Result<ElevationGrid> {
    if bytes.len() >= 4
        && ((bytes[0] == b'I' && bytes[1] == b'I' && bytes[2] == 42 && bytes[3] == 0)
            || (bytes[0] == b'M' && bytes[1] == b'M' && bytes[2] == 0 && bytes[3] == 42))
    {
        return parse_geotiff_grid(bytes, proj, crs);
    }
    let text = std::str::from_utf8(bytes)
        .map_err(|e| GeoError::ParseError(format!("invalid ASCII Grid UTF-8: {e}")))?;
    parse_ascii_grid(text, proj, crs)
}

/// An Esri ASCII Grid decoded: its samples on a lon/lat lattice, `north` and `west` being the
/// centres of the first row and first column.
struct DecodedAscii {
    width: usize,
    height: usize,
    west: f64,
    north: f64,
    cell_x: f64,
    cell_y: f64,
    values: Vec<f32>,
    no_data: Option<f32>,
}

fn decode_ascii(text: &str) -> Result<DecodedAscii> {
    let mut ncols: Option<usize> = None;
    let mut nrows: Option<usize> = None;
    let mut xll: Option<f64> = None;
    let mut yll: Option<f64> = None;
    let mut is_center = false;
    let mut cell_x: Option<f64> = None;
    let mut cell_y: Option<f64> = None;
    let mut nodata: Option<f32> = None;
    let mut values: Vec<f32> = Vec::new();

    for line in text.lines() {
        // The service answers in parts: after the grid comes the text of its projection.
        if matches!((ncols, nrows), (Some(w), Some(h)) if w > 0 && values.len() >= w * h) {
            break;
        }
        let trimmed = line.trim();
        if trimmed.is_empty() || trimmed.starts_with("--") || trimmed.starts_with("Content-") {
            continue;
        }
        let mut parts = trimmed.split_whitespace();
        let Some(first) = parts.next() else { continue };
        let key = first.to_ascii_lowercase();
        match key.as_str() {
            "ncols" => {
                ncols = parts.next().and_then(|v| v.parse().ok());
            }
            "nrows" => {
                nrows = parts.next().and_then(|v| v.parse().ok());
            }
            "xllcorner" => {
                xll = parts.next().and_then(|v| v.parse().ok());
            }
            "xllcenter" => {
                xll = parts.next().and_then(|v| v.parse().ok());
                is_center = true;
            }
            "yllcorner" => {
                yll = parts.next().and_then(|v| v.parse().ok());
            }
            "yllcenter" => {
                yll = parts.next().and_then(|v| v.parse().ok());
                is_center = true;
            }
            "cellsize" => {
                cell_x = parts.next().and_then(|v| v.parse().ok());
                cell_y = cell_x;
            }
            // What the service writes instead of `cellsize` when the cell is not square.
            "dx" => {
                cell_x = parts.next().and_then(|v| v.parse().ok());
            }
            "dy" => {
                cell_y = parts.next().and_then(|v| v.parse().ok());
            }
            "nodata_value" => {
                nodata = parts.next().and_then(|v| v.parse().ok());
            }
            _ => {
                for tok in trimmed.split_whitespace() {
                    let v = tok.parse::<f32>().map_err(|_| {
                        GeoError::ParseError(format!("invalid ASCII Grid elevation token '{tok}'"))
                    })?;
                    values.push(v);
                }
            }
        }
    }

    let width = ncols.ok_or_else(|| GeoError::ParseError("ASCII Grid missing ncols".into()))?;
    let height = nrows.ok_or_else(|| GeoError::ParseError("ASCII Grid missing nrows".into()))?;
    let x0 = xll.ok_or_else(|| GeoError::ParseError("ASCII Grid missing xllcorner".into()))?;
    let y0 = yll.ok_or_else(|| GeoError::ParseError("ASCII Grid missing yllcorner".into()))?;
    let missing_cell = || GeoError::ParseError("ASCII Grid missing cellsize".into());
    let cell_x = cell_x.ok_or_else(missing_cell)?;
    let cell_y = cell_y.ok_or_else(missing_cell)?;

    // `xllcorner`/`yllcorner` are the outer south-west corner of the first cell, so its centre is
    // half a cell in; `xllcenter`/`yllcenter` already are that centre.
    let offset = if is_center { 0.0 } else { 0.5 };
    Ok(DecodedAscii {
        width,
        height,
        west: x0 + offset * cell_x,
        north: y0 + offset * cell_y + (height.saturating_sub(1)) as f64 * cell_y,
        cell_x,
        cell_y,
        values,
        no_data: nodata,
    })
}

/// Parses an Esri ASCII Grid (`.asc` / `AAIGrid`) into [`ElevationGrid`].
///
/// Row 0 in ASCII Grid is the northernmost row (`max_lat`), which maps to the minimum `z`
/// coordinate in TerraCorsa (`+Z` is South).
pub fn parse_ascii_grid(
    text: &str,
    proj: &LocalProjection,
    crs: RasterCrs,
) -> Result<ElevationGrid> {
    let ascii = decode_ascii(text)?;
    let width = ascii.width;
    let height = ascii.height;
    let west_coord = ascii.west;
    let north_coord = ascii.north;
    let south_coord = north_coord - (height.saturating_sub(1)) as f64 * ascii.cell_y;

    let (origin_x, origin_z, cell_size_x, cell_size_z) = match crs {
        RasterCrs::GeographicDegrees => {
            let [ox, oz] = proj.project(north_coord, west_coord);
            let east_coord = west_coord + (width.saturating_sub(1)) as f64 * ascii.cell_x;
            let [ex, sz] = proj.project(south_coord, east_coord);
            let dx = (ex - ox).abs() / (width.saturating_sub(1).max(1)) as f64;
            let dz = (sz - oz).abs() / (height.saturating_sub(1).max(1)) as f64;
            (ox, oz, dx.max(0.01), dz.max(0.01))
        }
        RasterCrs::LocalMeters => {
            // In local meters, y0 is south (+Z) and north_coord is negative/smaller Z
            (west_coord, -north_coord, ascii.cell_x, ascii.cell_y)
        }
    };

    let mut values = ascii.values;
    fill_nodata_with_valid_average(&mut values, ascii.no_data);

    ElevationGrid::new(
        width,
        height,
        origin_x,
        origin_z,
        cell_size_x,
        cell_size_z,
        values,
        ascii.no_data,
    )
}

fn is_invalid_elevation(v: f32, nodata: Option<f32>) -> bool {
    !v.is_finite()
        || v <= -450.0
        || v >= 9000.0
        || nodata.is_some_and(|nd| (v - nd).abs() <= 1e-4 || v == nd)
}

fn fill_nodata_with_valid_average(values: &mut [f32], nodata: Option<f32>) {
    let mut sum = 0.0_f64;
    let mut count = 0usize;
    for &v in values.iter() {
        if !is_invalid_elevation(v, nodata) {
            sum += f64::from(v);
            count += 1;
        }
    }
    if count > 0 && count < values.len() {
        let avg = (sum / count as f64) as f32;
        for v in values.iter_mut() {
            if is_invalid_elevation(*v, nodata) {
                *v = avg;
            }
        }
    }
}

/// A baseline GeoTIFF decoded: its samples and what its tags say about where they sit, in the
/// file's own units. Nobody has decided yet whether `tie` is the outer corner of the first pixel
/// (GeoTIFF's default, `PixelIsArea`) or its centre (`PixelIsPoint`, GeoKey 1025 = 2).
pub(crate) struct DecodedTiff {
    pub(crate) width: usize,
    pub(crate) height: usize,
    pub(crate) scale: [f64; 3],
    pub(crate) tie: [f64; 6],
    pub(crate) pixel_is_point: bool,
    pub(crate) values: Vec<f32>,
    pub(crate) no_data_value: Option<f32>,
}

/// Parses a baseline or compressed/tiled GeoTIFF (32-bit float, 16-bit signed/unsigned int, or
/// 32-bit int; uncompressed, LZW, or Deflate; with optional horizontal/floating-point predictor)
/// using `ModelPixelScaleTag` (33550) and `ModelTiepointTag` (33922).
pub(crate) fn decode_geotiff(bytes: &[u8]) -> Result<DecodedTiff> {
    if bytes.len() < 8 {
        return Err(GeoError::ParseError("TIFF buffer too short".into()));
    }
    let le = match &bytes[0..4] {
        [b'I', b'I', 42, 0] => true,
        [b'M', b'M', 0, 42] => false,
        _ => return Err(GeoError::ParseError("invalid TIFF header magic".into())),
    };

    let read_u16 = |off: usize| -> Result<u16> {
        let s = bytes
            .get(off..off + 2)
            .ok_or_else(|| GeoError::ParseError("unexpected EOF reading TIFF u16".into()))?;
        Ok(if le {
            u16::from_le_bytes([s[0], s[1]])
        } else {
            u16::from_be_bytes([s[0], s[1]])
        })
    };
    let read_u32 = |off: usize| -> Result<u32> {
        let s = bytes
            .get(off..off + 4)
            .ok_or_else(|| GeoError::ParseError("unexpected EOF reading TIFF u32".into()))?;
        Ok(if le {
            u32::from_le_bytes([s[0], s[1], s[2], s[3]])
        } else {
            u32::from_be_bytes([s[0], s[1], s[2], s[3]])
        })
    };
    let read_f64 = |off: usize| -> Result<f64> {
        let s = bytes
            .get(off..off + 8)
            .ok_or_else(|| GeoError::ParseError("unexpected EOF reading TIFF f64".into()))?;
        Ok(if le {
            f64::from_le_bytes(s.try_into().unwrap())
        } else {
            f64::from_be_bytes(s.try_into().unwrap())
        })
    };

    let ifd_offset = read_u32(4)? as usize;
    let num_entries = read_u16(ifd_offset)? as usize;

    let mut width: Option<usize> = None;
    let mut height: Option<usize> = None;
    let mut bits_per_sample: u16 = 32;
    let mut sample_format: u16 = 3; // 3 = IEEE float
    let mut compression: u16 = 1;
    let mut predictor: u16 = 1;
    let mut rows_per_strip: Option<usize> = None;
    let mut strip_offsets: Vec<usize> = Vec::new();
    let mut strip_counts: Vec<usize> = Vec::new();
    let mut tile_width: Option<usize> = None;
    let mut tile_length: Option<usize> = None;
    let mut tile_offsets: Vec<usize> = Vec::new();
    let mut tile_counts: Vec<usize> = Vec::new();
    let mut pixel_scale: Option<[f64; 3]> = None;
    let mut tiepoint: Option<[f64; 6]> = None;
    let mut nodata: Option<f32> = None;
    let mut raster_type: Option<usize> = None;

    for i in 0..num_entries {
        let base = ifd_offset + 2 + i * 12;
        let tag = read_u16(base)?;
        let field_type = read_u16(base + 2)?;
        let count = read_u32(base + 4)? as usize;
        let val_or_off = read_u32(base + 8)?;

        let read_int_array = |cnt: usize, ftype: u16, raw_val: u32| -> Result<Vec<usize>> {
            let elem_size = match ftype {
                3 => 2, // SHORT
                4 => 4, // LONG
                _ => return Ok(vec![raw_val as usize]),
            };
            if cnt == 1 {
                let v = if ftype == 3 && !le {
                    (raw_val >> 16) as usize
                } else if ftype == 3 {
                    (raw_val & 0xFFFF) as usize
                } else {
                    raw_val as usize
                };
                return Ok(vec![v]);
            }
            if cnt * elem_size <= 4 {
                let mut out = Vec::with_capacity(cnt);
                for k in 0..cnt {
                    out.push(read_u16(base + 8 + k * 2)? as usize);
                }
                return Ok(out);
            }
            let off = raw_val as usize;
            let mut out = Vec::with_capacity(cnt);
            for k in 0..cnt {
                let v = if elem_size == 2 {
                    read_u16(off + k * 2)? as usize
                } else {
                    read_u32(off + k * 4)? as usize
                };
                out.push(v);
            }
            Ok(out)
        };

        let read_single_int = |ftype: u16, raw_val: u32| -> u32 {
            if ftype == 3 {
                if le {
                    raw_val & 0xFFFF
                } else {
                    raw_val >> 16
                }
            } else {
                raw_val
            }
        };

        match tag {
            256 => width = Some(read_single_int(field_type, val_or_off) as usize),
            257 => height = Some(read_single_int(field_type, val_or_off) as usize),
            258 => bits_per_sample = read_single_int(field_type, val_or_off) as u16,
            259 => compression = read_single_int(field_type, val_or_off) as u16,
            273 => strip_offsets = read_int_array(count, field_type, val_or_off)?,
            278 => rows_per_strip = Some(read_single_int(field_type, val_or_off) as usize),
            279 => strip_counts = read_int_array(count, field_type, val_or_off)?,
            317 => predictor = read_single_int(field_type, val_or_off) as u16,
            322 => tile_width = Some(read_single_int(field_type, val_or_off) as usize),
            323 => tile_length = Some(read_single_int(field_type, val_or_off) as usize),
            324 => tile_offsets = read_int_array(count, field_type, val_or_off)?,
            325 => tile_counts = read_int_array(count, field_type, val_or_off)?,
            339 => sample_format = read_single_int(field_type, val_or_off) as u16,
            33550 if field_type == 12 && count >= 2 => {
                let off = val_or_off as usize;
                let sx = read_f64(off)?;
                let sy = read_f64(off + 8)?;
                let sz = if count >= 3 { read_f64(off + 16)? } else { 0.0 };
                pixel_scale = Some([sx, sy, sz]);
            }
            33922 if field_type == 12 && count >= 6 => {
                let off = val_or_off as usize;
                tiepoint = Some([
                    read_f64(off)?,
                    read_f64(off + 8)?,
                    read_f64(off + 16)?,
                    read_f64(off + 24)?,
                    read_f64(off + 32)?,
                    read_f64(off + 40)?,
                ]);
            }
            // ModelTransformationTag: the affine matrix some servers write instead of the pair above.
            34264 if field_type == 12 && count >= 16 => {
                let off = val_or_off as usize;
                let m = |k: usize| read_f64(off + k * 8);
                if m(1)? != 0.0 || m(4)? != 0.0 {
                    return Err(GeoError::ParseError("rotated GeoTIFF".into()));
                }
                pixel_scale = Some([m(0)?, -m(5)?, 0.0]);
                tiepoint = Some([0.0, 0.0, 0.0, m(3)?, m(7)?, 0.0]);
            }
            42113 if field_type == 2 && count >= 1 => {
                let slice_opt = if count <= 4 {
                    bytes.get(base + 8..base + 8 + count)
                } else {
                    let off = val_or_off as usize;
                    bytes.get(off..off + count)
                };
                if let Some(slice) = slice_opt {
                    let s = String::from_utf8_lossy(slice)
                        .trim_end_matches('\0')
                        .trim()
                        .to_string();
                    nodata = s.parse::<f32>().ok();
                }
            }
            // GeoKeyDirectory: {version, revision, minor, count} then {key, where, count, value}.
            // Key 1025 (GTRasterTypeGeoKey) says whether the tiepoint is the centre of the first
            // pixel (2) or its outer corner (1, and the default when the key is absent).
            34735 if field_type == 3 && count >= 4 => {
                let values = read_int_array(count, field_type, val_or_off)?;
                let keys = values.get(3).copied().unwrap_or(0);
                for k in 0..keys {
                    let entry = 4 + k * 4;
                    let Some(&id) = values.get(entry) else { break };
                    let inline = values.get(entry + 1).copied().unwrap_or(0) == 0;
                    let value = values.get(entry + 3).copied().unwrap_or(0);
                    if id == 1025 && inline {
                        raster_type = Some(value);
                    }
                }
            }
            _ => {}
        }
    }

    if !matches!(compression, 1 | 5 | 8 | 32946) {
        return Err(GeoError::ParseError(format!(
            "unsupported GeoTIFF compression={compression} (expected uncompressed, LZW, or Deflate)"
        )));
    }
    if !matches!(predictor, 1..=3) {
        return Err(GeoError::ParseError(format!(
            "unsupported GeoTIFF predictor={predictor}"
        )));
    }
    let w = width.ok_or_else(|| GeoError::ParseError("TIFF missing ImageWidth".into()))?;
    let h = height.ok_or_else(|| GeoError::ParseError("TIFF missing ImageLength".into()))?;
    let sample_bytes = (bits_per_sample / 8) as usize;
    let total_samples = w * h;

    let raw_data = if !tile_offsets.is_empty() {
        let tw = tile_width.ok_or_else(|| GeoError::ParseError("TIFF missing TileWidth".into()))?;
        let th = tile_length.ok_or_else(|| GeoError::ParseError("TIFF missing TileLength".into()))?;
        let tiles_x = w.div_ceil(tw);
        let tiles_y = h.div_ceil(th);
        if tile_offsets.len() < tiles_x * tiles_y {
            return Err(GeoError::ParseError("TIFF TileOffsets count too small".into()));
        }
        let mut full = vec![0_u8; total_samples * sample_bytes];
        for ty in 0..tiles_y {
            for tx in 0..tiles_x {
                let idx = ty * tiles_x + tx;
                let off = tile_offsets[idx];
                let len = tile_counts
                    .get(idx)
                    .copied()
                    .unwrap_or_else(|| tw * th * sample_bytes);
                let slice = bytes
                    .get(off..off + len)
                    .ok_or_else(|| GeoError::ParseError("TIFF tile extends past end of buffer".into()))?;
                let mut tile_bytes = decompress_tiff_chunk(slice, compression, tw * th * sample_bytes)?;
                undo_tiff_predictor(&mut tile_bytes, tw, th, sample_bytes, predictor, le)?;
                let copy_w = tw.min(w.saturating_sub(tx * tw));
                let copy_h = th.min(h.saturating_sub(ty * th));
                for r in 0..copy_h {
                    let src_off = r * tw * sample_bytes;
                    let dst_row = ty * th + r;
                    let dst_off = (dst_row * w + tx * tw) * sample_bytes;
                    let row_bytes = copy_w * sample_bytes;
                    if src_off + row_bytes <= tile_bytes.len() && dst_off + row_bytes <= full.len() {
                        full[dst_off..dst_off + row_bytes]
                            .copy_from_slice(&tile_bytes[src_off..src_off + row_bytes]);
                    }
                }
            }
        }
        full
    } else {
        if strip_offsets.is_empty() {
            return Err(GeoError::ParseError("TIFF missing StripOffsets".into()));
        }
        let rps = rows_per_strip.unwrap_or(h).max(1);
        let mut raw_data = Vec::with_capacity(total_samples * sample_bytes);
        for (idx, &off) in strip_offsets.iter().enumerate() {
            let strip_rows = rps.min(h.saturating_sub(idx * rps)).max(1);
            let expected = strip_rows * w * sample_bytes;
            let len = strip_counts.get(idx).copied().unwrap_or(expected);
            let slice = bytes
                .get(off..off + len)
                .ok_or_else(|| GeoError::ParseError("TIFF strip extends past end of buffer".into()))?;
            let mut strip_bytes = decompress_tiff_chunk(slice, compression, expected)?;
            undo_tiff_predictor(&mut strip_bytes, w, strip_rows, sample_bytes, predictor, le)?;
            raw_data.extend_from_slice(&strip_bytes);
        }
        raw_data
    };

    if raw_data.len() < total_samples * sample_bytes {
        return Err(GeoError::ParseError(
            "TIFF pixel buffer smaller than width * height".into(),
        ));
    }

    let mut elevations = Vec::with_capacity(total_samples);
    for chunk in raw_data[..total_samples * sample_bytes].chunks_exact(sample_bytes) {
        let v = match (bits_per_sample, sample_format) {
            (32, 3) => {
                let arr: [u8; 4] = chunk.try_into().unwrap();
                if le {
                    f32::from_le_bytes(arr)
                } else {
                    f32::from_be_bytes(arr)
                }
            }
            (32, 2) => {
                let arr: [u8; 4] = chunk.try_into().unwrap();
                (if le {
                    i32::from_le_bytes(arr)
                } else {
                    i32::from_be_bytes(arr)
                }) as f32
            }
            (16, 2) => {
                let arr: [u8; 2] = chunk.try_into().unwrap();
                (if le {
                    i16::from_le_bytes(arr)
                } else {
                    i16::from_be_bytes(arr)
                }) as f32
            }
            (16, 1) => {
                let arr: [u8; 2] = chunk.try_into().unwrap();
                (if le {
                    u16::from_le_bytes(arr)
                } else {
                    u16::from_be_bytes(arr)
                }) as f32
            }
            _ => {
                return Err(GeoError::ParseError(format!(
                    "unsupported TIFF pixel layout: bits={bits_per_sample}, sample_format={sample_format}"
                )));
            }
        };
        elevations.push(v);
    }

    let scale = pixel_scale.unwrap_or([5.0, 5.0, 0.0]);
    let tie = tiepoint.unwrap_or([0.0, 0.0, 0.0, 0.0, 0.0, 0.0]);

    Ok(DecodedTiff {
        width: w,
        height: h,
        scale,
        tie,
        pixel_is_point: raster_type == Some(2),
        values: elevations,
        no_data_value: nodata,
    })
}

pub(crate) fn decompress_tiff_chunk(slice: &[u8], compression: u16, expected_len: usize) -> Result<Vec<u8>> {
    match compression {
        1 => Ok(slice.to_vec()),
        5 => decompress_tiff_lzw(slice, expected_len),
        8 | 32946 => {
            let mut decoder = ZlibDecoder::new(slice);
            let mut out = Vec::with_capacity(expected_len);
            decoder
                .read_to_end(&mut out)
                .map_err(|e| GeoError::ParseError(format!("TIFF Deflate error: {e}")))?;
            Ok(out)
        }
        other => Err(GeoError::ParseError(format!(
            "unsupported TIFF compression={other}"
        ))),
    }
}

fn decompress_tiff_lzw(data: &[u8], expected_len: usize) -> Result<Vec<u8>> {
    const CLEAR: u16 = 256;
    const EOI: u16 = 257;

    let mut table: Vec<Vec<u8>> = Vec::with_capacity(4096);
    let reset_table = |tbl: &mut Vec<Vec<u8>>| {
        tbl.clear();
        for i in 0..=255_u8 {
            tbl.push(vec![i]);
        }
        tbl.push(Vec::new()); // 256 CLEAR
        tbl.push(Vec::new()); // 257 EOI
    };
    reset_table(&mut table);

    let mut bit_pos: usize = 0;
    let total_bits = data.len() * 8;
    let read_code = |bit_pos: &mut usize, code_size: usize| -> u16 {
        if *bit_pos + code_size > total_bits {
            return EOI;
        }
        let mut val = 0_u16;
        for _ in 0..code_size {
            let byte_idx = *bit_pos >> 3;
            let bit_idx = 7 - (*bit_pos & 7);
            val = (val << 1) | u16::from((data[byte_idx] >> bit_idx) & 1);
            *bit_pos += 1;
        }
        val
    };

    let mut out = Vec::with_capacity(expected_len);
    let mut code_size = 9_usize;
    let mut old_code: Option<u16> = None;

    loop {
        let code = read_code(&mut bit_pos, code_size);
        if code == EOI {
            break;
        }
        if code == CLEAR {
            reset_table(&mut table);
            code_size = 9;
            let next = read_code(&mut bit_pos, code_size);
            if next == EOI {
                break;
            }
            let entry = table
                .get(next as usize)
                .ok_or_else(|| GeoError::ParseError("corrupt TIFF LZW stream".into()))?;
            out.extend_from_slice(entry);
            old_code = Some(next);
            continue;
        }

        let entry = if (code as usize) < table.len() {
            let e = table[code as usize].clone();
            if let Some(prev) = old_code {
                if table.len() < 4096 {
                    let mut combined = table[prev as usize].clone();
                    combined.push(e[0]);
                    table.push(combined);
                }
            }
            e
        } else if code as usize == table.len() {
            let prev = old_code
                .ok_or_else(|| GeoError::ParseError("corrupt TIFF LZW initial code".into()))?;
            let mut e = table[prev as usize].clone();
            e.push(e[0]);
            if table.len() < 4096 {
                table.push(e.clone());
            }
            e
        } else {
            return Err(GeoError::ParseError("invalid TIFF LZW code".into()));
        };

        out.extend_from_slice(&entry);
        old_code = Some(code);
        if table.len() == (1 << code_size) - 1 && code_size < 12 {
            code_size += 1;
        }
    }
    Ok(out)
}

pub(crate) fn undo_tiff_predictor(
    buf: &mut [u8],
    width: usize,
    height: usize,
    sample_bytes: usize,
    predictor: u16,
    le: bool,
) -> Result<()> {
    match predictor {
        1 => Ok(()),
        2 => {
            let row_bytes = width * sample_bytes;
            for r in 0..height {
                let Some(row) = buf.get_mut(r * row_bytes..(r + 1) * row_bytes) else {
                    break;
                };
                match sample_bytes {
                    1 => {
                        for c in 1..width {
                            row[c] = row[c].wrapping_add(row[c - 1]);
                        }
                    }
                    2 => {
                        let mut prev = if le {
                            u16::from_le_bytes([row[0], row[1]])
                        } else {
                            u16::from_be_bytes([row[0], row[1]])
                        };
                        for c in 1..width {
                            let off = c * 2;
                            let diff = if le {
                                u16::from_le_bytes([row[off], row[off + 1]])
                            } else {
                                u16::from_be_bytes([row[off], row[off + 1]])
                            };
                            prev = prev.wrapping_add(diff);
                            let out = if le { prev.to_le_bytes() } else { prev.to_be_bytes() };
                            row[off..off + 2].copy_from_slice(&out);
                        }
                    }
                    4 => {
                        let mut prev = if le {
                            u32::from_le_bytes([row[0], row[1], row[2], row[3]])
                        } else {
                            u32::from_be_bytes([row[0], row[1], row[2], row[3]])
                        };
                        for c in 1..width {
                            let off = c * 4;
                            let diff = if le {
                                u32::from_le_bytes([row[off], row[off + 1], row[off + 2], row[off + 3]])
                            } else {
                                u32::from_be_bytes([row[off], row[off + 1], row[off + 2], row[off + 3]])
                            };
                            prev = prev.wrapping_add(diff);
                            let out = if le { prev.to_le_bytes() } else { prev.to_be_bytes() };
                            row[off..off + 4].copy_from_slice(&out);
                        }
                    }
                    _ => {}
                }
            }
            Ok(())
        }
        3 => {
            if sample_bytes != 4 {
                return Err(GeoError::ParseError(format!(
                    "TIFF floating-point predictor requires 32-bit samples (got {} bytes)",
                    sample_bytes
                )));
            }
            let row_bytes = width * 4;
            let mut scratch = vec![0_u8; row_bytes];
            for r in 0..height {
                let Some(row) = buf.get_mut(r * row_bytes..(r + 1) * row_bytes) else {
                    break;
                };
                for i in 1..row_bytes {
                    row[i] = row[i].wrapping_add(row[i - 1]);
                }
                for c in 0..width {
                    let b_msb = row[c];
                    let b2 = row[width + c];
                    let b1 = row[2 * width + c];
                    let b_lsb = row[3 * width + c];
                    let dst = c * 4;
                    if le {
                        scratch[dst] = b_lsb;
                        scratch[dst + 1] = b1;
                        scratch[dst + 2] = b2;
                        scratch[dst + 3] = b_msb;
                    } else {
                        scratch[dst] = b_msb;
                        scratch[dst + 1] = b2;
                        scratch[dst + 2] = b1;
                        scratch[dst + 3] = b_lsb;
                    }
                }
                row.copy_from_slice(&scratch);
            }
            Ok(())
        }
        other => Err(GeoError::ParseError(format!(
            "unsupported TIFF predictor={other}"
        ))),
    }
}

/// Parses an uncompressed baseline GeoTIFF into an [`ElevationGrid`], taking the tiepoint as the
/// first node. The [`crs`](RasterCrs) decides what the file's units mean.
pub fn parse_geotiff_grid(
    bytes: &[u8],
    proj: &LocalProjection,
    crs: RasterCrs,
) -> Result<ElevationGrid> {
    let tiff = decode_geotiff(bytes)?;
    let w = tiff.width;
    let h = tiff.height;
    let scale = tiff.scale;
    let tie = tiff.tie;
    let nodata = tiff.no_data_value;
    let mut elevations = tiff.values;
    // Tiepoint maps pixel (i, j) -> model (X, Y)
    let west_x = tie[3] - tie[0] * scale[0];
    let north_y = tie[4] + tie[1] * scale[1];

    let (origin_x, origin_z, cell_size_x, cell_size_z) = match crs {
        RasterCrs::GeographicDegrees => {
            let [ox, oz] = proj.project(north_y, west_x);
            let east_lon = west_x + (w.saturating_sub(1)) as f64 * scale[0];
            let south_lat = north_y - (h.saturating_sub(1)) as f64 * scale[1];
            let [ex, sz] = proj.project(south_lat, east_lon);
            let dx = (ex - ox).abs() / (w.saturating_sub(1).max(1)) as f64;
            let dz = (sz - oz).abs() / (h.saturating_sub(1).max(1)) as f64;
            (ox, oz, dx.max(0.01), dz.max(0.01))
        }
        RasterCrs::LocalMeters => (west_x, -north_y, scale[0], scale[1]),
    };

    fill_nodata_with_valid_average(&mut elevations, nodata);

    ElevationGrid::new(
        w,
        h,
        origin_x,
        origin_z,
        cell_size_x,
        cell_size_z,
        elevations,
        nodata,
    )
}

/// Reads one IGN MDT tile — a GeoTIFF or an Esri ASCII Grid — into the lon/lat lattice it really
/// stands on.
///
/// The service georeferences its GeoTIFFs as `PixelIsArea`: the tiepoint is the outer north-west
/// corner of the first pixel, so the first sample sits half a cell in. Reading the tiepoint as a
/// sample shifts the whole tile half a cell (2.0 m north and 2.3 m east at MDT05), and since every
/// tile is anchored at its own corner the shift lands in a different place on each tile.
pub fn parse_mdt_tile(payload: &[u8]) -> Result<GeoRaster> {
    if payload.len() >= 4
        && ((payload[0] == b'I' && payload[1] == b'I' && payload[2] == 42 && payload[3] == 0)
            || (payload[0] == b'M' && payload[1] == b'M' && payload[2] == 0 && payload[3] == 42))
    {
        let tiff = decode_geotiff(payload)?;
        let half = if tiff.pixel_is_point { 0.0 } else { 0.5 };
        let west = tiff.tie[3] - tiff.tie[0] * tiff.scale[0] + half * tiff.scale[0];
        let north = tiff.tie[4] + tiff.tie[1] * tiff.scale[1] - half * tiff.scale[1];
        let mut values = tiff.values;
        fill_nodata_with_valid_average(&mut values, tiff.no_data_value);
        return GeoRaster::new(
            west,
            north,
            tiff.scale[0],
            tiff.scale[1],
            tiff.width,
            tiff.height,
            values,
            tiff.no_data_value,
        );
    }
    let text = std::str::from_utf8(payload)
        .map_err(|e| GeoError::ParseError(format!("invalid ASCII Grid UTF-8: {e}")))?;
    let ascii = decode_ascii(text)?;
    let mut values = ascii.values;
    fill_nodata_with_valid_average(&mut values, ascii.no_data);
    GeoRaster::new(
        ascii.west,
        ascii.north,
        ascii.cell_x,
        ascii.cell_y,
        ascii.width,
        ascii.height,
        values,
        ascii.no_data,
    )
}

/// Fetched IGN PNOA orthophoto tile.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct PnoaTile {
    pub bbox: BoundingBox,
    pub width: u32,
    pub height: u32,
    pub format: String,
    pub data: Vec<u8>,
}

/// How much aerial photo to fetch: ground resolution goal, texture cap and WMS tile size.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct OrthoMosaicRequest {
    pub target_mpp: f64,
    pub max_side: u32,
    pub tile_px: u32,
}

impl Default for OrthoMosaicRequest {
    fn default() -> Self {
        Self {
            target_mpp: ORTHO_TARGET_METERS_PER_PIXEL,
            max_side: ORTHO_MAX_TEXTURE_SIDE,
            tile_px: ORTHO_TILE_PIXELS,
        }
    }
}

/// What one terrain tile asks the aerial photo for: its exact box, the pixel side its texture
/// needs and the level of the global grid those pixels are read from.
///
/// The grid level is part of the request and not of the box: it comes from the near or far
/// resolution budget of the build, so every terrain tile of a build reads the same one or two
/// levels and the tiles they produced are shared between neighbours and between builds.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct OrthoPhotoRequest {
    pub bbox: BoundingBox,
    /// Output side in pixels: wide as tall as the terrain tile is.
    pub width: u32,
    pub height: u32,
    /// Level of the global grid. [`crate::providers::ortho_grid::ortho_grid_level_for`] of the
    /// budget the tile was planned with.
    pub level: u8,
    /// Rectangle to compose the pixels over, when the caller knows the mesh's metric rectangle.
    /// Without it the photo runs linearly in `(lat, lon)` over `bbox`, which the mesh only
    /// matches near the projection origin.
    #[serde(default)]
    pub metric_rect: Option<OrthoMetricRect>,
}

/// Rectángulo métrico `[min_x, min_z, max_x, max_z]` de `proj` sobre el que se compone una foto:
/// los centros de píxel avanzan linealmente en `(x, z)`, igual que las UV de la malla, así que
/// foto y geometría coinciden aunque la loseta esté lejos del origen de la proyección.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct OrthoMetricRect {
    pub local_rect: [f64; 4],
    pub proj: LocalProjection,
}

/// Composes the photo of one request out of the global grid tiles: over its metric rectangle when
/// it carries one, over its geographic box otherwise.
pub fn compose_ortho_photo(request: &OrthoPhotoRequest, images: &[OrthoGridImage]) -> Result<Vec<u8>> {
    let width = request.width.max(1);
    let height = request.height.max(1);
    match &request.metric_rect {
        Some(metric) => compose_ortho_rect_from_grid(
            metric.local_rect,
            &metric.proj,
            width,
            height,
            request.level,
            images,
        ),
        None => compose_ortho_from_grid(&request.bbox, width, height, request.level, images),
    }
}

/// One terrain-sized orthophoto composed from the global grid, with the cache and fallback facts
/// the pipeline needs to explain what the terrain looks like.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct OrthoTilePhoto {
    /// PNG bytes of the composed photo, exactly `width × height`, North at the top.
    pub data: Vec<u8>,
    pub width: u32,
    pub height: u32,
    /// Every global tile of this photo came from the disk without any HTTP request.
    pub cached: bool,
    /// Some global tile only arrived as the 256 px copy (or not at all) and its place is either
    /// blurred or grey.
    pub low_quality: bool,
    /// Retries spent fetching the global tiles of this photo (the fallbacks count on top).
    pub retries: u32,
    /// Global grid tiles this photo needed, how many were already on disk and how many did not
    /// arrive at all.
    #[serde(default)]
    pub grid_tiles: u32,
    #[serde(default)]
    pub grid_cached: u32,
    #[serde(default)]
    pub grid_missing: u32,
}

/// How a photo pass went over the global grid: what it asked the IGN for and where it came from.
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct OrthoGridFetch {
    /// Distinct global tiles the pass needed, counted once even when two terrain tiles share one.
    pub tiles: u32,
    /// Of those, the ones taken from the disk cache.
    pub cached: u32,
    /// Of those, the ones that only arrived as a coarse copy.
    pub low_quality: u32,
    /// Of those, the ones that were on disk only as a coarse copy and came back at full size from
    /// the network, replacing it.
    #[serde(default)]
    pub improved: u32,
    /// Of those, the ones that did not arrive at all.
    pub failed: u32,
    pub retries: u32,
    pub failures: Vec<OrthoFailure>,
}

/// Every terrain tile of one pass, composed together so a shared global tile is asked for once.
pub struct OrthoPhotoBatch {
    /// One result per request, in the same order.
    pub photos: Vec<std::result::Result<OrthoTilePhoto, GeoError>>,
    pub grid: OrthoGridFetch,
}

/// What one global tile gave: its bytes (full size or the coarse copy), where they came from and
/// the failure that kept the full-size image away.
struct FetchedGridTile {
    bytes: Option<Vec<u8>>,
    cached: bool,
    low_quality: bool,
    /// The tile was on disk only as its coarse copy and the full-size image arrived this time.
    improved: bool,
    retries: u32,
    failure: Option<OrthoFailure>,
}

/// Stitched aerial photo plus what it cost, so the activity log can say it all.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct OrthoMosaic {
    /// PNG bytes of the composed photo, North at the top.
    pub data: Vec<u8>,
    pub width: u32,
    pub height: u32,
    pub meters_per_pixel: f64,
    pub tiles_total: u32,
    pub tiles_cached: u32,
    pub tiles_failed: u32,
    /// Tiles that only arrived as a coarse copy and are stretched over their place.
    pub tiles_low_quality: u32,
    pub retries: u32,
    /// True when the box needed more than `max_side` pixels and the photo was shrunk to fit.
    pub capped: bool,
    pub failures: Vec<OrthoFailure>,
}

/// What one mosaic tile produced; the mosaic counts these after the workers finish.
struct TileOutcome {
    data: Option<Vec<u8>>,
    cached: bool,
    retries: u32,
    failure: Option<OrthoFailure>,
    /// The full-size request failed and this is the coarse copy of the same box.
    low_quality: bool,
}

/// Client for IGN PNOA WMS (`https://www.ign.es/wms-inspire/pnoa-ma`) with persistent
/// quantized disk caching.
pub struct PnoaWmsClient {
    pub base_url: String,
    transport: Arc<dyn HttpTransport>,
    cache: Option<OrthoDiskCache>,
    ortho_attempts: u32,
    compose_round: usize,
    parallel_tiles: usize,
    sleeper: Arc<dyn Sleeper>,
    scheduler: Arc<HostScheduler>,
    /// The network is there: a tile that is on disk only as its coarse copy is asked for again at
    /// the size the build wanted instead of being served blurred for the rest of the cache's life.
    refresh_degraded: bool,
    /// Tiles whose coarse copy was already asked for again in this build: a tile that keeps
    /// failing costs one request per build, not one per pass over the grid.
    degraded_retried: DegradedRetryLedger,
}

impl PnoaWmsClient {
    pub fn new() -> Self {
        let base_url = spain_manifest_capability(CapabilityKind::Ortho)
            .map(|c| c.url)
            .unwrap_or_else(|| IGN_PNOA_WMS_BASE_URL.to_string());
        Self::with_transport_and_cache(
            base_url,
            Arc::new(CurlHttpTransport {
                connect_timeout: Duration::from_secs(5),
                max_time: Duration::from_secs(15),
                ..CurlHttpTransport::default()
            }),
            Some(OrthoDiskCache::default()),
        )
    }

    pub fn with_transport(base_url: impl Into<String>, transport: Arc<dyn HttpTransport>) -> Self {
        Self::with_transport_and_cache(base_url, transport, None)
    }

    pub fn with_transport_and_cache(
        base_url: impl Into<String>,
        transport: Arc<dyn HttpTransport>,
        cache: Option<OrthoDiskCache>,
    ) -> Self {
        let base_url = base_url.into();
        let cap = spain_manifest_capability(CapabilityKind::Ortho);
        let ortho_attempts = cap
            .as_ref()
            .and_then(|c| c.max_attempts)
            .map(|a| a.max(1))
            .unwrap_or(ORTHO_MAX_ATTEMPTS);
        let compose_round = cap
            .as_ref()
            .and_then(|c| c.compose_round)
            .map(|r| r.max(1))
            .unwrap_or(ORTHO_COMPOSE_ROUND);
        let parallel_tiles = cap
            .as_ref()
            .and_then(|c| c.concurrency)
            .map(|c| c.max(1) as usize)
            .unwrap_or(ORTHO_MAX_PARALLEL_TILES);
        let sleeper: Arc<dyn Sleeper> = Arc::new(ThreadSleeper);
        let scheduler = build_client_scheduler(cap.as_ref(), &base_url, Arc::clone(&sleeper));
        Self {
            base_url,
            transport,
            cache,
            ortho_attempts,
            compose_round,
            parallel_tiles,
            sleeper,
            scheduler,
            refresh_degraded: true,
            degraded_retried: DegradedRetryLedger::new(),
        }
    }

    /// Sets whether the network may be asked again for a tile that is on disk only as its coarse
    /// copy. Offline builds turn it off: they serve what the cache holds and say so in the journal.
    pub fn with_degraded_refresh(mut self, enabled: bool) -> Self {
        self.refresh_degraded = enabled;
        self
    }

    /// Shares the ledger of the tiles already asked for again with the other passes of the same
    /// build, so a tile that keeps failing is asked for once per build.
    pub fn with_degraded_ledger(mut self, ledger: DegradedRetryLedger) -> Self {
        self.degraded_retried = ledger;
        self
    }

    /// True when this build may ask the network for the full-size image of `tile`: the network is
    /// allowed and the tile has not been tried yet, so a tile that keeps failing is asked for at
    /// most once per build.
    fn claim_degraded_retry(&self, tile: OrthoGridTile) -> bool {
        self.refresh_degraded && self.degraded_retried.claim(tile)
    }

    /// Replaces the wait strategy so tests never sleep for real.
    pub fn with_sleeper(mut self, sleeper: Arc<dyn Sleeper>) -> Self {
        let cap = spain_manifest_capability(CapabilityKind::Ortho);
        self.scheduler = build_client_scheduler(cap.as_ref(), &self.base_url, Arc::new(NoopSleeper));
        self.sleeper = sleeper;
        self
    }

    /// Attaches a shared [`HostScheduler`] so host rate limits are shared across providers.
    pub fn with_scheduler(mut self, scheduler: Arc<HostScheduler>) -> Self {
        self.scheduler = scheduler;
        self
    }

    /// Overrides the number of tries (1 for offline builds, which must not wait between retries).
    pub fn with_ortho_attempts(mut self, attempts: u32) -> Self {
        self.ortho_attempts = attempts.max(1);
        self
    }

    /// Builds a WMS 1.3.0 `GetMap` URL using `EPSG:4326` (`min_lat,min_lon,max_lat,max_lon` axis order).
    pub fn build_get_map_url(
        &self,
        bbox: &BoundingBox,
        width: u32,
        height: u32,
        format: &str,
    ) -> String {
        format!(
            "{}?SERVICE=WMS&VERSION=1.3.0&REQUEST=GetMap&LAYERS=OI.OrthoimageCoverage&STYLES=&CRS=EPSG:4326&BBOX={:.6},{:.6},{:.6},{:.6}&WIDTH={}&HEIGHT={}&FORMAT={}",
            self.base_url.trim_end_matches('?'),
            bbox.min_lat,
            bbox.min_lon,
            bbox.max_lat,
            bbox.max_lon,
            width.max(1),
            height.max(1),
            urlencoding::encode(format)
        )
    }

    /// Builds a WMS 1.3.0 `GetMap` URL using `CRS:84` (`min_lon,min_lat,max_lon,max_lat` axis order)
    /// and JPEG output (`image/jpeg`).
    pub fn build_pnoa_crs84_jpeg_url(&self, bbox: &BoundingBox, width: u32, height: u32) -> String {
        format!(
            "{}?SERVICE=WMS&VERSION=1.3.0&REQUEST=GetMap&LAYERS=OI.OrthoimageCoverage&STYLES=&CRS=CRS:84&BBOX={:.6},{:.6},{:.6},{:.6}&WIDTH={}&HEIGHT={}&FORMAT=image/jpeg",
            self.base_url.trim_end_matches('?'),
            bbox.min_lon,
            bbox.min_lat,
            bbox.max_lon,
            bbox.max_lat,
            width.max(1),
            height.max(1),
        )
    }

    /// Downloads an IGN PNOA orthophoto, retrying transient failures (5xx, timeouts, network
    /// errors and a 200 that is not an image), validates JPEG/PNG magic bytes before caching and
    /// returns [`FetchOutcome`]. Request-dependent 4xx are not retried.
    pub fn fetch_ortho_bbox_cached(
        &self,
        bbox: BoundingBox,
        width: u32,
        height: u32,
    ) -> Result<FetchOutcome<Vec<u8>>> {
        self.fetch_ortho_bbox_with_report(bbox, width, height)
            .map(|(outcome, _attempts)| outcome)
    }

    /// Same as [`Self::fetch_ortho_bbox_cached`] but also reports how many attempts it took, so
    /// the caller can count retries in the activity log.
    pub fn fetch_ortho_bbox_with_report(
        &self,
        bbox: BoundingBox,
        width: u32,
        height: u32,
    ) -> Result<(FetchOutcome<Vec<u8>>, u32)> {
        let w = width.max(1);
        let h = height.max(1);
        let cache_key = OrthoDiskCache::cache_key(&bbox, w, h);
        self.fetch_ortho_with_key(bbox, w, h, cache_key)
    }

    /// Fetches one orthophoto under an explicit cache key. Mosaic tiles use an aligned key so a
    /// tile cached by a neighbouring build is never reused shifted a few pixels.
    fn fetch_ortho_with_key(
        &self,
        bbox: BoundingBox,
        width: u32,
        height: u32,
        cache_key: String,
    ) -> Result<(FetchOutcome<Vec<u8>>, u32)> {
        self.fetch_ortho_keyed(bbox, width, height, cache_key, self.ortho_attempts)
    }

    /// Fetches one orthophoto under an explicit cache key with its own budget of tries: the retry
    /// of a tile that is on disk only as its coarse copy is a single request, so a failing tile
    /// costs one request per build and not the full retry budget of a first-time tile.
    fn fetch_ortho_keyed(
        &self,
        bbox: BoundingBox,
        width: u32,
        height: u32,
        cache_key: String,
        max_attempts: u32,
    ) -> Result<(FetchOutcome<Vec<u8>>, u32)> {
        let max_attempts = max_attempts.max(1);
        let w = width.max(1);
        let h = height.max(1);

        if let Some(cache) = &self.cache {
            if let Some((bytes, path)) = cache.get(&cache_key) {
                return Ok((
                    FetchOutcome {
                        data: bytes,
                        cache_hit: true,
                        source: format!("disk-cache:{}", path.display()),
                        tiles: None,
                    },
                    0,
                ));
            }
        }

        let (clat, clon) = bbox.center();
        if !SpainIgnProvider::in_spain_envelope(clat, clon) {
            return Err(GeoError::UnsupportedRegion(
                "orthophoto unavailable: PNOA only covers Spain".to_string(),
            ));
        }
        let url = self.build_pnoa_crs84_jpeg_url(&bbox, w, h);

        let mut attempts = 0;
        loop {
            attempts += 1;
            let mut retry_after_wait: Option<Duration> = None;
            let resp_res = {
                let _permit = self.scheduler.acquire(&url);
                self.transport.get(&url)
            };
            let failure = match resp_res {
                Ok(resp) if (200..300).contains(&resp.status) => {
                    if detect_image_extension(&resp.body).is_none() {
                        OrthoFailure::new(
                            PNOA_PROVIDER_NAME,
                            OrthoFailureKind::NotAnImage,
                            Some(resp.status),
                            attempts,
                        )
                    } else {
                        if let Some(cache) = &self.cache {
                            let _ = cache.put(&cache_key, &resp.body);
                        }
                        return Ok((
                            FetchOutcome {
                                data: resp.body,
                                cache_hit: false,
                                source: url,
                                tiles: None,
                            },
                            attempts,
                        ));
                    }
                }
                Ok(resp) if retryable_http_status(resp.status) => {
                    if resp.status == 429 {
                        let delay = parse_retry_after(resp.header("retry-after"));
                        self.scheduler.record_rate_limit_backoff(&url, delay);
                        retry_after_wait = Some(delay);
                    }
                    OrthoFailure::new(
                        PNOA_PROVIDER_NAME,
                        OrthoFailureKind::Http,
                        Some(resp.status),
                        attempts,
                    )
                }
                // 4xx driven by the request itself: repeating it would fail the same way.
                Ok(resp) => {
                    return Err(GeoError::OrthoUnavailable(OrthoFailure::new(
                        PNOA_PROVIDER_NAME,
                        OrthoFailureKind::Http,
                        Some(resp.status),
                        attempts,
                    )))
                }
                Err(error) => OrthoFailure::new(
                    PNOA_PROVIDER_NAME,
                    ortho_transport_failure_kind(&error),
                    None,
                    attempts,
                ),
            };

            if attempts >= max_attempts {
                return Err(GeoError::OrthoUnavailable(failure));
            }
            let wait = retry_after_wait.unwrap_or_else(|| {
                ORTHO_RETRY_DELAYS[(attempts as usize - 1).min(ORTHO_RETRY_DELAYS.len() - 1)]
            });
            self.sleeper.sleep(wait);
        }
    }

    /// Fetches one terrain tile composed from the global grid, reusing every global tile that is
    /// already on disk and asking the IGN only for the ones that are not.
    ///
    /// The full-size image of a global tile is checked first and then its coarse copy. A coarse
    /// copy is a degraded copy: in a build with network it is asked for again at full size (once)
    /// and replaced when it arrives, and only an offline build serves it as it is.
    pub fn fetch_ortho_tile_cached(&self, request: OrthoPhotoRequest) -> Result<OrthoTilePhoto> {
        self.fetch_ortho_tile_inner(request, true)
    }

    /// Same as [`Self::fetch_ortho_tile_cached`] but ignores a cached coarse copy and retries the
    /// full-size image of the global tiles that only have one: this is what the app's «Reintentar»
    /// button calls, and it never re-downloads a tile that already arrived whole.
    pub fn fetch_ortho_tile_refresh(&self, request: OrthoPhotoRequest) -> Result<OrthoTilePhoto> {
        self.fetch_ortho_tile_inner(request, false)
    }

    /// Composes the photo of every terrain tile of a build in one pass over the global grid: a
    /// tile that two neighbouring terrain tiles share is downloaded and decoded once.
    pub fn fetch_ortho_tiles_cached(&self, requests: &[OrthoPhotoRequest]) -> OrthoPhotoBatch {
        self.fetch_ortho_tiles_inner(requests, true)
    }

    /// Fetches and decodes distinct global grid tiles, reusing disk cache entries and asking
    /// the IGN only for missing tiles.
    pub fn fetch_grid_images_cached(
        &self,
        tiles: &[OrthoGridTile],
    ) -> (Vec<OrthoGridImage>, OrthoGridFetch) {
        let fetched = self.fetch_grid_tiles(tiles, true);
        let mut grid = OrthoGridFetch {
            tiles: tiles.len() as u32,
            ..OrthoGridFetch::default()
        };
        let mut images = Vec::with_capacity(tiles.len());
        for (tile, item) in tiles.iter().zip(fetched) {
            if item.cached {
                grid.cached += 1;
            }
            if item.low_quality {
                grid.low_quality += 1;
            }
            if item.improved {
                grid.improved += 1;
            }
            if item.bytes.is_none() {
                grid.failed += 1;
            }
            grid.retries = grid.retries.saturating_add(item.retries);
            if let Some(failure) = item.failure {
                grid.failures.push(failure);
            }
            if let Some(bytes) = item.bytes.as_deref() {
                if let Ok((width, height, rgb)) = decode_ortho_image(bytes) {
                    images.push(OrthoGridImage {
                        tile: *tile,
                        width,
                        height,
                        rgb,
                    });
                }
            }
        }
        (images, grid)
    }

    fn fetch_ortho_tile_inner(
        &self,
        request: OrthoPhotoRequest,
        use_coarse_cache: bool,
    ) -> Result<OrthoTilePhoto> {
        let mut batch = self.fetch_ortho_tiles_inner(std::slice::from_ref(&request), use_coarse_cache);
        batch.photos.pop().unwrap_or_else(|| {
            Err(GeoError::OrthoUnavailable(OrthoFailure::new(
                PNOA_PROVIDER_NAME,
                OrthoFailureKind::Network,
                None,
                1,
            )))
        })
    }

    fn fetch_ortho_tiles_inner(
        &self,
        requests: &[OrthoPhotoRequest],
        use_coarse_cache: bool,
    ) -> OrthoPhotoBatch {
        let mut photos: Vec<Option<std::result::Result<OrthoTilePhoto, GeoError>>> =
            (0..requests.len()).map(|_| None).collect();

        // Every distinct global tile of the pass, counted once: two terrain tiles of the same
        // build share their border tiles and must not fetch them twice.
        let mut needed: BTreeMap<OrthoGridTile, ()> = BTreeMap::new();
        for (index, request) in requests.iter().enumerate() {
            let (clat, clon) = request.bbox.center();
            if !SpainIgnProvider::in_spain_envelope(clat, clon) {
                photos[index] = Some(Err(GeoError::UnsupportedRegion(
                    "orthophoto unavailable: PNOA only covers Spain".to_string(),
                )));
                continue;
            }
            for tile in ortho_grid_tiles_covering(&request.bbox, request.level) {
                needed.insert(tile, ());
            }
        }
        let tiles: Vec<OrthoGridTile> = needed.into_keys().collect();
        let fetched = self.fetch_grid_tiles(&tiles, use_coarse_cache);
        let slot: HashMap<OrthoGridTile, usize> = tiles
            .iter()
            .enumerate()
            .map(|(index, tile)| (*tile, index))
            .collect();

        let mut grid = OrthoGridFetch {
            tiles: tiles.len() as u32,
            ..OrthoGridFetch::default()
        };
        for tile in &fetched {
            if tile.cached {
                grid.cached += 1;
            }
            if tile.low_quality {
                grid.low_quality += 1;
            }
            if tile.improved {
                grid.improved += 1;
            }
            if tile.bytes.is_none() {
                grid.failed += 1;
            }
            grid.retries = grid.retries.saturating_add(tile.retries);
            if let Some(failure) = &tile.failure {
                grid.failures.push(failure.clone());
            }
        }

        let compose_round = self.compose_round.max(1);
        for (round, chunk) in requests.chunks(compose_round).enumerate() {
            let first = round * compose_round;
            let mut round_tiles: Vec<OrthoGridTile> = Vec::new();
            for (offset, request) in chunk.iter().enumerate() {
                if photos[first + offset].is_some() {
                    continue;
                }
                for tile in ortho_grid_tiles_covering(&request.bbox, request.level) {
                    if !round_tiles.contains(&tile) {
                        round_tiles.push(tile);
                    }
                }
            }

            // Decoded once per round and dropped before the next one: a whole-box decode would
            // keep hundreds of megabytes of pixels alive for nothing. A round is decoded on every
            // thread the pool has, in tile order, so the images reach the compose step in the same
            // order they always did.
            let images: Vec<OrthoGridImage> = round_tiles
                .par_iter()
                .filter_map(|tile| {
                    let &index = slot.get(tile)?;
                    let bytes = fetched[index].bytes.as_deref()?;
                    let (width, height, rgb) = decode_ortho_image(bytes).ok()?;
                    Some(OrthoGridImage {
                        tile: *tile,
                        width,
                        height,
                        rgb,
                    })
                })
                .collect();

            // Cada foto de la ronda se compone en su propio hilo: leer las teselas que le tocan y
            // escribir su PNG no depende de las demás, y el resultado se guarda en el sitio de su
            // petición, así que el orden de la respuesta no cambia.
            let composed: Vec<Option<std::result::Result<OrthoTilePhoto, GeoError>>> = chunk
                .par_iter()
                .enumerate()
                .map(|(offset, request)| {
                    if photos[first + offset].is_some() {
                        return None;
                    }
                    let covered = ortho_grid_tiles_covering(&request.bbox, request.level);
                    let grid_tiles = covered.len() as u32;
                    let mut grid_cached = 0_u32;
                    let mut grid_missing = 0_u32;
                    let mut retries = 0_u32;
                    let mut low_quality = false;
                    let mut first_failure: Option<OrthoFailure> = None;
                    for tile in &covered {
                        let Some(&index) = slot.get(tile) else {
                            grid_missing += 1;
                            continue;
                        };
                        let tile = &fetched[index];
                        retries = retries.saturating_add(tile.retries);
                        if tile.cached {
                            grid_cached += 1;
                        }
                        if tile.low_quality || tile.bytes.is_none() {
                            low_quality = true;
                        }
                        if tile.bytes.is_none() {
                            grid_missing += 1;
                            if first_failure.is_none() {
                                first_failure = tile.failure.clone();
                            }
                        }
                    }

                    if grid_tiles > 0 && grid_missing == grid_tiles {
                        return Some(Err(GeoError::OrthoUnavailable(
                            first_failure.unwrap_or_else(|| {
                                OrthoFailure::new(
                                    PNOA_PROVIDER_NAME,
                                    OrthoFailureKind::Network,
                                    None,
                                    1,
                                )
                            }),
                        )));
                    }

                    let width = request.width.max(1);
                    let height = request.height.max(1);
                    Some(
                        compose_ortho_photo(request, &images).map(|data| OrthoTilePhoto {
                            data,
                            width,
                            height,
                            cached: grid_cached == grid_tiles && grid_missing == 0,
                            low_quality,
                            retries,
                            grid_tiles,
                            grid_cached,
                            grid_missing,
                        }),
                    )
                })
                .collect();
            for (offset, photo) in composed.into_iter().enumerate() {
                if let Some(photo) = photo {
                    photos[first + offset] = Some(photo);
                }
            }
        }

        OrthoPhotoBatch {
            photos: photos
                .into_iter()
                .map(|photo| {
                    photo.unwrap_or_else(|| {
                        Err(GeoError::OrthoUnavailable(OrthoFailure::new(
                            PNOA_PROVIDER_NAME,
                            OrthoFailureKind::Network,
                            None,
                            1,
                        )))
                    })
                })
                .collect(),
            grid,
        }
    }

    /// Fetches every distinct global tile of a pass, a couple at a time, with the same retries and
    /// the same coarse fallback as the rest of the provider.
    fn fetch_grid_tiles(
        &self,
        tiles: &[OrthoGridTile],
        use_coarse_cache: bool,
    ) -> Vec<FetchedGridTile> {
        let total = tiles.len();
        let outcomes: Mutex<Vec<Option<FetchedGridTile>>> =
            Mutex::new((0..total).map(|_| None).collect());
        let next = AtomicUsize::new(0);
        let workers = total.min(self.parallel_tiles.max(1));

        std::thread::scope(|scope| {
            for _ in 0..workers {
                scope.spawn(|| loop {
                    let index = next.fetch_add(1, Ordering::SeqCst);
                    if index >= total {
                        break;
                    }
                    let outcome = self.fetch_grid_tile(tiles[index], use_coarse_cache);
                    if let Ok(mut slots) = outcomes.lock() {
                        slots[index] = Some(outcome);
                    }
                });
            }
        });

        outcomes
            .into_inner()
            .unwrap_or_default()
            .into_iter()
            .map(|outcome| {
                outcome.unwrap_or(FetchedGridTile {
                    bytes: None,
                    cached: false,
                    low_quality: false,
                    improved: false,
                    retries: 0,
                    failure: Some(OrthoFailure::new(
                        PNOA_PROVIDER_NAME,
                        OrthoFailureKind::Network,
                        None,
                        1,
                    )),
                })
            })
            .collect()
    }

    /// Fetches one global tile at [`ORTHO_GRID_TILE_PIXELS`] and, when the IGN refuses that size,
    /// its coarse copy at [`ORTHO_FALLBACK_TILE_PX`] of the same square of ground.
    ///
    /// A tile that only has its coarse copy on disk is a degraded tile: a build with network asks
    /// for the full size once and replaces the copy when it arrives, and only then falls back to
    /// the blurred one. A good copy is never replaced by a worse one: when the full-size image is
    /// on disk the network is not even asked.
    fn fetch_grid_tile(&self, tile: OrthoGridTile, use_coarse_cache: bool) -> FetchedGridTile {
        let Some(bbox) = tile.bbox() else {
            return FetchedGridTile {
                bytes: None,
                cached: false,
                low_quality: false,
                improved: false,
                retries: 0,
                failure: Some(OrthoFailure::new(
                    PNOA_PROVIDER_NAME,
                    OrthoFailureKind::Network,
                    None,
                    1,
                )),
            };
        };
        let full_side = ORTHO_GRID_TILE_PIXELS;
        let full_key = tile.cache_key(PNOA_CACHE_TAG, full_side);
        let (coarse_side, _) = fallback_tile_size(full_side, full_side);
        let has_coarse = coarse_side != full_side;
        let coarse_key = tile.cache_key(PNOA_CACHE_TAG, coarse_side);

        let cache = self.cache.as_ref();
        let cached_full = cache.and_then(|c| c.get(&full_key).map(|(bytes, _)| bytes));
        if let Some(bytes) = cached_full {
            return FetchedGridTile {
                bytes: Some(bytes),
                cached: true,
                low_quality: false,
                improved: false,
                retries: 0,
                failure: None,
            };
        }
        // The coarse copy is the degraded copy of this tile: what one failed build left on disk.
        let coarse_on_disk = has_coarse && cache.is_some_and(|c| c.has(&coarse_key));
        let cached_coarse = match (coarse_on_disk && use_coarse_cache, cache) {
            (true, Some(c)) => c.get(&coarse_key).map(|(bytes, _)| bytes),
            _ => None,
        };
        // With network, a blurred copy is worth one more request at the size the build wanted.
        if cached_coarse.is_some() && !self.claim_degraded_retry(tile) {
            return FetchedGridTile {
                bytes: cached_coarse,
                cached: true,
                low_quality: true,
                improved: false,
                retries: 0,
                failure: None,
            };
        }
        // The improvement of an already blurred tile is a single request; a first-time tile and an
        // explicit refresh keep the retry budget of the provider.
        let max_attempts = if cached_coarse.is_some() {
            1
        } else {
            self.ortho_attempts
        };

        let failure =
            match self.fetch_ortho_keyed(bbox, full_side, full_side, full_key.clone(), max_attempts) {
                Ok((outcome, attempts)) => {
                    if let Some(cache) = cache {
                        // The full-size copy makes the blurred one worthless.
                        if coarse_on_disk {
                            cache.discard(&coarse_key);
                        }
                        cache.clear_degraded(&full_key);
                    }
                    return FetchedGridTile {
                        bytes: Some(outcome.data),
                        cached: outcome.cache_hit,
                        low_quality: false,
                        improved: coarse_on_disk,
                        retries: attempts.saturating_sub(1),
                        failure: None,
                    };
                }
                Err(GeoError::OrthoUnavailable(failure)) => failure,
                Err(_) => OrthoFailure::new(PNOA_PROVIDER_NAME, OrthoFailureKind::Network, None, 1),
            };

        // Nothing better arrived: the blurred copy on disk is still the best this build has.
        if let Some(bytes) = cached_coarse {
            return FetchedGridTile {
                bytes: Some(bytes),
                cached: true,
                low_quality: true,
                improved: false,
                retries: failure.attempts.saturating_sub(1),
                failure: None,
            };
        }

        if !has_coarse {
            return FetchedGridTile {
                bytes: None,
                cached: false,
                low_quality: false,
                improved: false,
                retries: failure.attempts.saturating_sub(1),
                failure: Some(failure),
            };
        }
        match self.fetch_ortho_keyed(
            bbox,
            coarse_side,
            coarse_side,
            coarse_key.clone(),
            self.ortho_attempts,
        ) {
            Ok((outcome, attempts)) => {
                if let Some(cache) = cache {
                    // Whatever this build keeps of the tile is blurred: the note says that, so the
                    // next build with network asks for the full size again.
                    let _ = cache.mark_degraded(&coarse_key, full_side, coarse_side);
                }
                FetchedGridTile {
                    bytes: Some(outcome.data),
                    cached: outcome.cache_hit,
                    low_quality: true,
                    improved: false,
                    retries: failure
                        .attempts
                        .saturating_sub(1)
                        .saturating_add(attempts.saturating_sub(1)),
                    failure: None,
                }
            }
            Err(_) => FetchedGridTile {
                bytes: None,
                cached: false,
                low_quality: false,
                improved: false,
                retries: failure.attempts.saturating_sub(1),
                failure: Some(failure),
            },
        }
    }

    /// Fetches the aerial photo as a grid of WMS tiles and stitches them into one PNG:
    /// 1–2 m/px while it fits under the texture cap, a few requests at a time, cached per tile so
    /// a single failed tile neither discards the good ones nor forces a full re-download.
    pub fn fetch_ortho_mosaic_cached(
        &self,
        bbox: BoundingBox,
        request: OrthoMosaicRequest,
    ) -> Result<OrthoMosaic> {
        let (clat, clon) = bbox.center();
        if !SpainIgnProvider::in_spain_envelope(clat, clon) {
            return Err(GeoError::UnsupportedRegion(
                "orthophoto unavailable: PNOA only covers Spain".to_string(),
            ));
        }

        let plan = plan_ortho_mosaic(&bbox, request.target_mpp, request.max_side, request.tile_px)?;
        let total = plan.tiles.len();
        let outcomes: Mutex<Vec<Option<TileOutcome>>> =
            Mutex::new((0..total).map(|_| None).collect());
        let next = AtomicUsize::new(0);
        let workers = total.min(self.parallel_tiles.max(1));

        std::thread::scope(|scope| {
            for _ in 0..workers {
                scope.spawn(|| loop {
                    let index = next.fetch_add(1, Ordering::SeqCst);
                    if index >= total {
                        break;
                    }
                    let outcome = self.fetch_mosaic_tile(&plan.tiles[index]);
                    if let Ok(mut slots) = outcomes.lock() {
                        slots[index] = Some(outcome);
                    }
                });
            }
        });

        let outcomes = outcomes.into_inner().unwrap_or_default();
        let mut bytes: Vec<Option<Vec<u8>>> = Vec::with_capacity(total);
        let mut tiles_cached = 0_u32;
        let mut tiles_failed = 0_u32;
        let mut tiles_low_quality = 0_u32;
        let mut retries = 0_u32;
        let mut failures = Vec::new();
        let mut first_failure: Option<OrthoFailure> = None;

        for outcome in outcomes.into_iter() {
            let Some(outcome) = outcome else {
                tiles_failed += 1;
                bytes.push(None);
                continue;
            };
            retries += outcome.retries;
            if outcome.cached {
                tiles_cached += 1;
            }
            if outcome.low_quality {
                tiles_low_quality += 1;
            }
            if let Some(failure) = outcome.failure {
                tiles_failed += 1;
                if first_failure.is_none() {
                    first_failure = Some(failure.clone());
                }
                failures.push(failure);
                bytes.push(None);
            } else {
                bytes.push(outcome.data);
            }
        }

        if tiles_failed == total as u32 {
            return Err(GeoError::OrthoUnavailable(first_failure.unwrap_or_else(
                || OrthoFailure::new(PNOA_PROVIDER_NAME, OrthoFailureKind::Network, None, 1),
            )));
        }

        let data = compose_ortho_mosaic(&plan, &bytes)?;
        Ok(OrthoMosaic {
            data,
            width: plan.width,
            height: plan.height,
            meters_per_pixel: plan.meters_per_pixel,
            tiles_total: total as u32,
            tiles_cached,
            tiles_failed,
            tiles_low_quality,
            retries,
            capped: plan.capped,
            failures,
        })
    }

    /// Fetches one mosaic tile and, when the full-size request fails, its coarse copy of the same
    /// box at [`ORTHO_FALLBACK_TILE_PX`]; the IGN often answers the small one when it refuses the
    /// big one, and a blurry roof reads far better than a grey hole.
    fn fetch_mosaic_tile(&self, tile: &MosaicTile) -> TileOutcome {
        let key = OrthoDiskCache::aligned_cache_key(&tile.bbox, tile.width, tile.height);
        let full = self.fetch_ortho_with_key(tile.bbox, tile.width, tile.height, key);
        let failure = match full {
            Ok((outcome, attempts)) => {
                return TileOutcome {
                    data: Some(outcome.data),
                    cached: outcome.cache_hit,
                    retries: attempts.saturating_sub(1),
                    failure: None,
                    low_quality: false,
                }
            }
            Err(GeoError::OrthoUnavailable(failure)) => failure,
            Err(_) => OrthoFailure::new(PNOA_PROVIDER_NAME, OrthoFailureKind::Network, None, 1),
        };

        let (fallback_w, fallback_h) = fallback_tile_size(tile.width, tile.height);
        let fallback_key = OrthoDiskCache::aligned_cache_key(&tile.bbox, fallback_w, fallback_h);
        match self.fetch_ortho_with_key(tile.bbox, fallback_w, fallback_h, fallback_key) {
            Ok((outcome, attempts)) => TileOutcome {
                data: Some(outcome.data),
                cached: outcome.cache_hit,
                retries: failure.attempts.saturating_sub(1) + attempts.saturating_sub(1),
                failure: None,
                low_quality: true,
            },
            Err(_) => TileOutcome {
                data: None,
                cached: false,
                retries: failure.attempts.saturating_sub(1),
                failure: Some(failure),
                low_quality: false,
            },
        }
    }

    /// Downloads an orthophoto tile from IGN PNOA WMS.
    pub fn fetch_orthophoto(
        &self,
        bbox: &BoundingBox,
        width: u32,
        height: u32,
        format: &str,
    ) -> Result<PnoaTile> {
        let url = self.build_get_map_url(bbox, width, height, format);
        let resp = self.transport.get(&url)?;
        if !(200..300).contains(&resp.status) {
            return Err(GeoError::HttpError {
                status: Some(resp.status),
                url,
                message: String::from_utf8_lossy(&resp.body).into_owned(),
            });
        }
        Ok(PnoaTile {
            bbox: *bbox,
            width,
            height,
            format: format.to_string(),
            data: resp.body,
        })
    }
}

impl Default for PnoaWmsClient {
    fn default() -> Self {
        Self::new()
    }
}

/// Size of the coarse copy of a tile: at most [`ORTHO_FALLBACK_TILE_PX`] on its long side and the
/// same proportions, so it lands in the same rectangle.
fn fallback_tile_size(width: u32, height: u32) -> (u32, u32) {
    let long = width.max(height).max(1);
    if long <= ORTHO_FALLBACK_TILE_PX {
        return (width.max(1), height.max(1));
    }
    let scale = ORTHO_FALLBACK_TILE_PX as f64 / long as f64;
    (
        ((width as f64 * scale).round() as u32).max(1),
        ((height as f64 * scale).round() as u32).max(1),
    )
}

/// Statuses worth a second try: server-side failures, plus 408/429 which are not about the URL.
fn retryable_http_status(status: u16) -> bool {
    (500..=599).contains(&status) || status == 408 || status == 429
}

/// Classifies a transport error without keeping its (sometimes HTML) message.
fn ortho_transport_failure_kind(error: &GeoError) -> OrthoFailureKind {
    match error {
        GeoError::HttpError { message, .. } => {
            let message = message.to_ascii_lowercase();
            if message.contains("timed out") || message.contains("timeout") {
                OrthoFailureKind::Timeout
            } else {
                OrthoFailureKind::Network
            }
        }
        _ => OrthoFailureKind::Network,
    }
}

/// Parsed `bu:Building` record from Catastro INSPIRE WFS carrying `currentUse`.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct CatastroBuilding {
    pub refcat: Option<String>,
    pub current_use: Option<String>,
    pub patches: Vec<Vec<[f64; 2]>>,
    pub footprint: BuildingFootprint,
}

/// Parsed `bu:BuildingPart` record from Catastro INSPIRE WFS together with its building reference.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct CatastroPart {
    pub refcat: Option<String>,
    pub footprint: BuildingFootprint,
}

/// Exterior polygon of a Catastro `cp:CadastralParcel` in local meters.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct CatastroParcel {
    pub refcat: String,
    pub polygon: Vec<[f64; 2]>,
    #[serde(default)]
    pub area_m2: Option<f64>,
}

/// Full Catastro WFS payload for one tile: building parts (with inherited use) and agricultural parcels.
#[derive(Debug, Clone, PartialEq, Default, Serialize, Deserialize)]
pub struct CatastroTileData {
    pub parts: Vec<CatastroPart>,
    #[serde(default)]
    pub parcels: Vec<CatastroParcel>,
}

/// Client for Spain's Dirección General del Catastro INSPIRE WFS (`bu-ext2d:Building`, `BuildingPart`, `cp:CadastralParcel`).
pub struct CatastroWfsClient {
    pub base_url: String,
    transport: Arc<dyn HttpTransport>,
}

impl CatastroWfsClient {
    pub fn new() -> Self {
        Self::with_transport(
            CATASTRO_WFS_BASE_URL,
            Arc::new(CurlHttpTransport::default()),
        )
    }

    pub fn with_transport(base_url: impl Into<String>, transport: Arc<dyn HttpTransport>) -> Self {
        Self {
            base_url: base_url.into(),
            transport,
        }
    }

    /// Builds a WFS 2.0.0 `GetFeature` URL for INSPIRE `bu:BuildingPart` footprints within `bbox`.
    ///
    /// The `Building` layer comes with `numberOfFloorsAboveGround` empty; only the
    /// `BuildingPart` layer carries the floors, so that is what this URL asks for.
    pub fn build_get_feature_url(&self, bbox: &BoundingBox) -> String {
        self.build_wfs_url(&self.base_url, "bu:BuildingPart", bbox)
    }

    /// Builds a WFS 2.0.0 `GetFeature` URL for INSPIRE `bu:Building` footprints (carrying `currentUse`).
    pub fn build_buildings_url(&self, bbox: &BoundingBox) -> String {
        self.build_wfs_url(&self.base_url, "bu:Building", bbox)
    }

    /// Builds a WFS 2.0.0 `GetFeature` URL for INSPIRE `cp:CadastralParcel` polygons within `bbox`.
    pub fn build_parcels_url(&self, bbox: &BoundingBox) -> String {
        let cp_base = if self.base_url.contains("wfsBU.aspx") {
            self.base_url.replace("wfsBU.aspx", "wfsCP.aspx")
        } else {
            CATASTRO_CP_WFS_BASE_URL.to_string()
        };
        self.build_wfs_url(&cp_base, "cp:CadastralParcel", bbox)
    }

    fn build_wfs_url(&self, base: &str, type_name: &str, bbox: &BoundingBox) -> String {
        format!(
            "{}?SERVICE=WFS&VERSION=2.0.0&REQUEST=GetFeature&TYPENAMES={type_name}&SRSNAME=EPSG:4326&BBOX={:.6},{:.6},{:.6},{:.6},EPSG:4326",
            base.trim_end_matches('?'),
            bbox.min_lat,
            bbox.min_lon,
            bbox.max_lat,
            bbox.max_lon
        )
    }

    fn get_xml(&self, url: &str) -> Result<String> {
        let resp = self.transport.get(url)?;
        if !(200..300).contains(&resp.status) {
            return Err(GeoError::HttpError {
                status: Some(resp.status),
                url: url.to_string(),
                message: String::from_utf8_lossy(&resp.body).into_owned(),
            });
        }
        Ok(decode_catastro_xml_bytes(&resp.body))
    }

    /// Fetches and parses Catastro INSPIRE GML building parts into [`BuildingFootprint`]s.
    pub fn fetch_building_parts(
        &self,
        bbox: &BoundingBox,
        proj: &LocalProjection,
    ) -> Result<Vec<BuildingFootprint>> {
        let xml = self.get_xml(&self.build_get_feature_url(bbox))?;
        parse_catastro_gml(&xml, proj)
    }

    /// Fetches `bu:Building` elements (which carry `currentUse`) from Catastro WFS.
    pub fn fetch_buildings(
        &self,
        bbox: &BoundingBox,
        proj: &LocalProjection,
    ) -> Result<Vec<CatastroBuilding>> {
        let xml = self.get_xml(&self.build_buildings_url(bbox))?;
        parse_catastro_buildings(&xml, proj)
    }

    /// Fetches `cp:CadastralParcel` exterior polygons from Catastro WFS.
    pub fn fetch_parcels(
        &self,
        bbox: &BoundingBox,
        proj: &LocalProjection,
    ) -> Result<Vec<CatastroParcel>> {
        let xml = self.get_xml(&self.build_parcels_url(bbox))?;
        parse_catastro_parcels_gml(&xml, proj)
    }

    /// Fetches building parts, enriches them with `currentUse` from `bu:Building`, and when
    /// agricultural buildings are present also fetches their parcel outlines from `cp:CadastralParcel`.
    pub fn fetch_tile_data(
        &self,
        bbox: &BoundingBox,
        proj: &LocalProjection,
    ) -> Result<CatastroTileData> {
        let parts_xml = self.get_xml(&self.build_get_feature_url(bbox))?;
        let mut parts = parse_catastro_gml_parts(&parts_xml, proj)?;
        if parts.is_empty() {
            return Ok(CatastroTileData::default());
        }
        if let Ok(buildings) = self.fetch_buildings(bbox, proj) {
            assign_catastro_building_uses(&mut parts, &buildings);
        }
        let has_agricultural = parts
            .iter()
            .any(|p| is_agricultural_use(&p.footprint.kind));
        let parcels = if has_agricultural {
            self.fetch_parcels(bbox, proj).unwrap_or_default()
        } else {
            Vec::new()
        };
        Ok(CatastroTileData { parts, parcels })
    }
}

impl Default for CatastroWfsClient {
    fn default() -> Self {
        Self::new()
    }
}

/// Catastro WFS declares `encoding="ISO-8859-1"` and sometimes emits Latin-1 bytes in XML comments.
fn decode_catastro_xml_bytes(bytes: &[u8]) -> String {
    match std::str::from_utf8(bytes) {
        Ok(s) => s.to_string(),
        Err(_) => bytes.iter().map(|&b| b as char).collect(),
    }
}

fn is_agricultural_use(kind: &str) -> bool {
    let lower = kind.trim().to_ascii_lowercase();
    lower.contains("agricult")
}

fn strip_catastro_prefix(raw: &str) -> &str {
    raw.trim()
        .strip_prefix("ES.SDGC.BU.")
        .or_else(|| raw.trim().strip_prefix("ES.SDGC.CP."))
        .unwrap_or(raw.trim())
}

fn part_base_refcat(raw: &str) -> String {
    let stripped = strip_catastro_prefix(raw);
    if let Some(idx) = stripped.to_ascii_lowercase().find("_part") {
        return stripped[..idx].to_string();
    }
    if let Some(idx) = stripped.to_ascii_lowercase().find(".part") {
        return stripped[..idx].to_string();
    }
    stripped.to_string()
}

fn stable_catastro_numeric_id(raw: &str, fallback: i64) -> i64 {
    let stripped = strip_catastro_prefix(raw);
    if !stripped.chars().any(|c| c.is_ascii_alphabetic()) {
        let digits: String = raw.chars().filter(|c| c.is_ascii_digit()).collect();
        if let Ok(parsed) = digits.parse::<i64>() {
            return parsed;
        }
    }
    if stripped.is_empty() {
        return fallback;
    }
    // 62-bit positive FNV-1a hash so alphanumeric refcats differing only in letters never collide.
    let mut hash: u64 = 0xcbf2_9ce4_8422_2325;
    for b in stripped.as_bytes() {
        hash ^= u64::from(*b);
        hash = hash.wrapping_mul(0x0100_0000_01b3);
    }
    ((hash & ((1u64 << 62) - 1)).max(1)) as i64
}

fn parse_pos_list(raw_pos: &str, proj: &LocalProjection) -> Option<Vec<[f64; 2]>> {
    let nums: Vec<f64> = raw_pos
        .split_whitespace()
        .filter_map(|t| t.parse::<f64>().ok())
        .collect();
    if nums.len() < 6 {
        return None;
    }
    // INSPIRE EPSG:4326 posList uses (lat lon ...) axis order; detect if swapped
    let mut polygon = Vec::with_capacity(nums.len() / 2);
    let lat_first = (nums[0] - proj.origin_lat()).abs() < (nums[1] - proj.origin_lat()).abs()
        || (nums[0] >= 25.0 && nums[0] <= 45.0 && nums[1] >= -20.0 && nums[1] <= 5.0);
    for &[c0, c1] in nums.as_chunks::<2>().0 {
        let (lat, lon) = if lat_first { (c0, c1) } else { (c1, c0) };
        polygon.push(proj.project(lat, lon));
    }
    (polygon.len() >= 3).then_some(polygon)
}

fn extract_exterior_rings(node: roxmltree::Node<'_, '_>, proj: &LocalProjection) -> Vec<Vec<[f64; 2]>> {
    let mut rings = Vec::new();
    for desc in node.descendants() {
        if desc.tag_name().name() == "exterior" {
            for pos in desc.descendants() {
                if pos.tag_name().name() == "posList" {
                    if let Some(txt) = pos.text() {
                        if let Some(poly) = parse_pos_list(txt, proj) {
                            rings.push(poly);
                        }
                    }
                }
            }
        }
    }
    if rings.is_empty() {
        for desc in node.descendants() {
            if desc.tag_name().name() == "posList"
                && !desc.ancestors().any(|a| a.tag_name().name() == "interior")
            {
                if let Some(txt) = desc.text() {
                    if let Some(poly) = parse_pos_list(txt, proj) {
                        rings.push(poly);
                        break;
                    }
                }
            }
        }
    }
    rings
}

fn point_in_ring_local(x: f64, z: f64, ring: &[[f64; 2]]) -> bool {
    if ring.len() < 3 {
        return false;
    }
    let mut inside = false;
    let n = ring.len();
    let mut j = n - 1;
    for i in 0..n {
        let [xi, zi] = ring[i];
        let [xj, zj] = ring[j];
        let intersects = ((zi > z) != (zj > z))
            && (x < (xj - xi) * (z - zi) / (zj - zi + 1e-18) + xi);
        if intersects {
            inside = !inside;
        }
        j = i;
    }
    inside
}

fn ring_centroid(ring: &[[f64; 2]]) -> Option<[f64; 2]> {
    if ring.is_empty() {
        return None;
    }
    let n = if ring.len() >= 2 && ring.first() == ring.last() {
        ring.len() - 1
    } else {
        ring.len()
    };
    if n == 0 {
        return None;
    }
    let (sx, sz) = ring[..n].iter().fold((0.0, 0.0), |acc, p| (acc.0 + p[0], acc.1 + p[1]));
    Some([sx / n as f64, sz / n as f64])
}

fn parse_building_node(
    node: roxmltree::Node<'_, '_>,
    proj: &LocalProjection,
    fallback_id: i64,
    require_geometry: bool,
) -> Option<CatastroBuilding> {
    let gml_id = node
        .attribute(("http://www.opengis.net/gml/3.2", "id"))
        .or_else(|| node.attribute("gml:id"));
    let mut local_id: Option<&str> = None;
    let mut reference: Option<&str> = None;
    let mut levels: Option<u16> = None;
    let mut explicit_height: Option<f32> = None;
    let mut current_use: Option<String> = None;

    for desc in node.descendants() {
        match desc.tag_name().name() {
            "localId" if local_id.is_none() => {
                local_id = desc.text().map(str::trim).filter(|t| !t.is_empty());
            }
            "reference" if reference.is_none() => {
                reference = desc.text().map(str::trim).filter(|t| !t.is_empty());
            }
            "numberOfFloorsAboveGround" => {
                if let Some(txt) = desc.text() {
                    levels = txt.trim().parse::<u16>().ok();
                }
            }
            "value"
                if desc
                    .parent()
                    .is_some_and(|p| p.tag_name().name() == "heightAboveGround") =>
            {
                if let Some(txt) = desc.text() {
                    explicit_height = txt.trim().parse::<f32>().ok();
                }
            }
            "heightAboveGround" => {
                if explicit_height.is_none() {
                    if let Some(txt) = desc.text() {
                        explicit_height = txt.trim().parse::<f32>().ok();
                    }
                }
            }
            "currentUse" => {
                if let Some(txt) = desc.text() {
                    let t = txt.trim();
                    if !t.is_empty() {
                        current_use = Some(t.to_string());
                    }
                }
            }
            _ => {}
        }
    }

    let patches = extract_exterior_rings(node, proj);
    if require_geometry && patches.is_empty() {
        return None;
    }
    let polygon = patches.first().cloned().unwrap_or_default();
    let id_source = local_id.or(gml_id).or(reference).unwrap_or("");
    let id = stable_catastro_numeric_id(id_source, fallback_id);
    let refcat = reference
        .map(part_base_refcat)
        .or_else(|| local_id.map(part_base_refcat))
        .or_else(|| gml_id.map(part_base_refcat))
        .filter(|s| !s.is_empty());

    let height_m = explicit_height
        .or_else(|| levels.map(|l| (l as f32) * 3.1))
        .unwrap_or(7.5);

    let footprint = BuildingFootprint {
        id,
        polygon,
        height_m,
        levels,
        kind: current_use.clone().unwrap_or_else(|| "building".to_string()),
        name: None,
        amenity_or_shop: None,
        roof_shape: None,
        building_colour: None,
        roof_colour: None,
        building_material: None,
    };
    Some(CatastroBuilding {
        refcat,
        current_use,
        patches,
        footprint,
    })
}

/// Parses Catastro `bu:Building` GML elements carrying `currentUse`.
pub fn parse_catastro_buildings(
    xml: &str,
    proj: &LocalProjection,
) -> Result<Vec<CatastroBuilding>> {
    let doc = roxmltree::Document::parse(xml)?;
    let mut out = Vec::new();
    let mut auto_id = 1_i64;
    for node in doc.descendants() {
        if node.tag_name().name() != "Building" {
            continue;
        }
        let fid = auto_id;
        auto_id += 1;
        if let Some(building) = parse_building_node(node, proj, fid, false) {
            out.push(building);
        }
    }
    Ok(out)
}

/// Assigns each building part the `currentUse` of its parent `bu:Building` (first by cadastral
/// reference, then by geometric containment of the part inside a building's footprint).
pub fn assign_catastro_building_uses(
    parts: &mut [CatastroPart],
    buildings: &[CatastroBuilding],
) {
    if buildings.is_empty() || parts.is_empty() {
        return;
    }
    let mut by_ref: HashMap<&str, &str> = HashMap::new();
    for b in buildings {
        if let (Some(refcat), Some(use_val)) = (b.refcat.as_deref(), b.current_use.as_deref()) {
            by_ref.entry(refcat).or_insert(use_val);
        }
    }

    for part in parts.iter_mut() {
        if !part.footprint.kind.eq_ignore_ascii_case("building") && !part.footprint.kind.is_empty() {
            continue;
        }
        if let Some(refcat) = part.refcat.as_deref() {
            if let Some(&use_val) = by_ref.get(refcat) {
                part.footprint.kind = use_val.to_string();
                continue;
            }
        }
        // Geometric containment fallback when references do not match.
        let sample = ring_centroid(&part.footprint.polygon)
            .or_else(|| part.footprint.polygon.first().copied());
        if let Some([cx, cz]) = sample {
            if let Some(found) = buildings.iter().find(|b| {
                b.current_use.is_some()
                    && b.patches
                        .iter()
                        .any(|patch| point_in_ring_local(cx, cz, patch))
            }) {
                if let Some(use_val) = &found.current_use {
                    part.footprint.kind = use_val.clone();
                }
            }
        }
    }
}

/// Parses Catastro INSPIRE WFS GML (`Building` / `BuildingPart` elements) into [`CatastroPart`]s.
///
/// When both `Building` and `BuildingPart` elements appear in the document, parts inherit
/// `currentUse` from their parent `Building` (by reference or containment) and only parts are
/// emitted so building footprints are never duplicated.
pub fn parse_catastro_gml_parts(xml: &str, proj: &LocalProjection) -> Result<Vec<CatastroPart>> {
    let doc = roxmltree::Document::parse(xml)?;
    let mut buildings = Vec::new();
    let mut parts = Vec::new();
    let mut auto_id = 1_i64;

    for node in doc.descendants() {
        let local_name = node.tag_name().name();
        if local_name != "Building" && local_name != "BuildingPart" {
            continue;
        }
        let fid = auto_id;
        auto_id += 1;
        let Some(member) =
            parse_building_node(node, proj, fid, local_name == "BuildingPart")
        else {
            continue;
        };
        if local_name == "Building" {
            buildings.push(member);
        } else {
            parts.push(CatastroPart {
                refcat: member.refcat,
                footprint: member.footprint,
            });
        }
    }

    if parts.is_empty() {
        return Ok(buildings
            .into_iter()
            .filter(|b| !b.patches.is_empty())
            .map(|b| CatastroPart {
                refcat: b.refcat,
                footprint: b.footprint,
            })
            .collect());
    }

    assign_catastro_building_uses(&mut parts, &buildings);
    Ok(parts)
}

/// Parses Catastro INSPIRE WFS GML (`Building` / `BuildingPart` elements) into local [`BuildingFootprint`]s.
pub fn parse_catastro_gml(xml: &str, proj: &LocalProjection) -> Result<Vec<BuildingFootprint>> {
    Ok(parse_catastro_gml_parts(xml, proj)?
        .into_iter()
        .map(|p| p.footprint)
        .collect())
}

/// Parses Catastro INSPIRE `cp:CadastralParcel` GML into local exterior parcel rings.
pub fn parse_catastro_parcels_gml(
    xml: &str,
    proj: &LocalProjection,
) -> Result<Vec<CatastroParcel>> {
    let doc = roxmltree::Document::parse(xml)?;
    let mut parcels = Vec::new();
    for node in doc.descendants() {
        if node.tag_name().name() != "CadastralParcel" {
            continue;
        }
        let gml_id = node
            .attribute(("http://www.opengis.net/gml/3.2", "id"))
            .or_else(|| node.attribute("gml:id"));
        let mut national_ref: Option<&str> = None;
        let mut local_id: Option<&str> = None;
        let mut area_m2: Option<f64> = None;
        for desc in node.descendants() {
            match desc.tag_name().name() {
                "nationalCadastralReference" if national_ref.is_none() => {
                    national_ref = desc.text().map(str::trim).filter(|t| !t.is_empty());
                }
                "localId" if local_id.is_none() => {
                    local_id = desc.text().map(str::trim).filter(|t| !t.is_empty());
                }
                "areaValue" if area_m2.is_none() => {
                    area_m2 = desc.text().and_then(|t| t.trim().parse::<f64>().ok());
                }
                _ => {}
            }
        }
        let Some(refcat) = national_ref
            .or(local_id)
            .or_else(|| gml_id.map(strip_catastro_prefix))
            .map(str::to_string)
            .filter(|s| !s.is_empty())
        else {
            continue;
        };
        for polygon in extract_exterior_rings(node, proj) {
            parcels.push(CatastroParcel {
                refcat: refcat.clone(),
                polygon,
                area_m2,
            });
        }
    }
    Ok(parcels)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::providers::http::MockHttpTransport;

    /// The answer as the service sends it: a part with the grid, whose cell is not always square,
    /// and another with the projection.
    #[test]
    fn the_multipart_answer_of_the_wcs_keeps_its_decimals() {
        let answer = "\r\n--wcs\r\nContent-Type: application/asc\r\n\
            Content-ID: coverage/out.asc\r\nContent-Disposition: INLINE; filename=out.asc\r\n\r\n\
            ncols        3\nnrows        2\nxllcorner    -5.900000000000\n\
            yllcorner    40.150000000000\ndx           0.000040000000\ndy           0.000050000000\n\
             512.125 512.250 512.375\n 511.125 511.250 511.500\n\
            \r\n--wcs\r\nContent-Type: text/plain\r\nContent-Disposition: INLINE; filename=out.prj\r\n\r\n\
            GEOGCS[\"GCS_WGS_1984\",UNIT[\"Degree\",0.017453292519943295]]\r\n--wcs--\r\n";
        let raster = parse_mdt_tile(answer.as_bytes()).expect("multipart answer");
        assert_eq!((raster.width, raster.height), (3, 2));
        assert_eq!(raster.elevations[..3], [512.125, 512.250, 512.375]);
        assert!((raster.d_lon - 0.00004).abs() < 1e-12 && (raster.d_lat - 0.00005).abs() < 1e-12);
        assert!((raster.west - (-5.9 + 0.00002)).abs() < 1e-9);
        assert!((raster.north - (40.15 + 0.000075)).abs() < 1e-9);
    }

    #[test]
    fn ign_wcs_url_and_ascii_grid_parser() {
        let bbox = BoundingBox::new(40.78, -4.01, 40.79, -4.00).unwrap();
        let client = IgnWcsClient::new();
        let url =
            client.build_get_coverage_url(&bbox, IgnMdtDataset::Mdt05, IgnGridFormat::AsciiGrid);
        assert!(url.contains("servicios.idee.es/wcs-inspire/mdt"));
        assert!(url.contains("Elevacion4258_5"));
        assert!(url.contains("SUBSET=Long("));

        let ascii = "\
ncols 3
nrows 3
xllcenter -4.010000
yllcenter 40.780000
cellsize 0.005000
NODATA_value -9999
1200.0 1210.0 1220.0
1150.0 1160.0 1170.0
1100.0 1110.0 1120.0
";
        let proj = LocalProjection::new(40.785, -4.005).unwrap();
        let grid = parse_ascii_grid(ascii, &proj, RasterCrs::GeographicDegrees).unwrap();
        assert_eq!(grid.width, 3);
        assert_eq!(grid.height, 3);
        // Row 0 is North (min Z), row 2 is South (max Z)
        assert_eq!(grid.get(0, 0), Some(1200.0));
        assert_eq!(grid.get(2, 2), Some(1120.0));
        let center_elev = grid.sample(0.0, 0.0);
        assert!((center_elev - 1160.0).abs() < 2.0, "center={center_elev}");
    }

    #[test]
    fn geotiff_uncompressed_float32_parser() {
        // Construct a minimal valid little-endian 2x2 Float32 GeoTIFF with ModelPixelScale + ModelTiepoint
        let mut buf = Vec::<u8>::new();
        // Header: II, 42, IFD offset = 8
        buf.extend_from_slice(b"II");
        buf.extend_from_slice(&42u16.to_le_bytes());
        buf.extend_from_slice(&8u32.to_le_bytes());

        // IFD at offset 8: 9 entries -> 2 + 9*12 + 4 = 114 bytes -> ends at 122
        let pixel_scale_off = 122u32; // 24 bytes -> 146
        let tiepoint_off = 146u32; // 48 bytes -> 194
        let data_off = 194u32; // 16 bytes (4 floats)

        buf.extend_from_slice(&9u16.to_le_bytes());
        let mut push_entry = |tag: u16, ftype: u16, count: u32, val: u32| {
            buf.extend_from_slice(&tag.to_le_bytes());
            buf.extend_from_slice(&ftype.to_le_bytes());
            buf.extend_from_slice(&count.to_le_bytes());
            buf.extend_from_slice(&val.to_le_bytes());
        };
        push_entry(256, 4, 1, 2); // ImageWidth = 2
        push_entry(257, 4, 1, 2); // ImageLength = 2
        push_entry(258, 3, 1, 32); // BitsPerSample = 32
        push_entry(259, 3, 1, 1); // Compression = None
        push_entry(273, 4, 1, data_off); // StripOffsets
        push_entry(279, 4, 1, 16); // StripByteCounts
        push_entry(339, 3, 1, 3); // SampleFormat = Float
        push_entry(33550, 12, 3, pixel_scale_off); // ModelPixelScale
        push_entry(33922, 12, 6, tiepoint_off); // ModelTiepoint
        buf.extend_from_slice(&0u32.to_le_bytes()); // Next IFD = 0

        assert_eq!(buf.len(), pixel_scale_off as usize);
        for v in [5.0f64, 5.0, 0.0] {
            buf.extend_from_slice(&v.to_le_bytes());
        }
        assert_eq!(buf.len(), tiepoint_off as usize);
        for v in [0.0f64, 0.0, 0.0, -2.5, 2.5, 0.0] {
            buf.extend_from_slice(&v.to_le_bytes());
        }
        assert_eq!(buf.len(), data_off as usize);
        for v in [500.0f32, 510.0, 520.0, 530.0] {
            buf.extend_from_slice(&v.to_le_bytes());
        }

        let proj = LocalProjection::new(40.0, -4.0).unwrap();
        let grid = parse_geotiff_grid(&buf, &proj, RasterCrs::LocalMeters).unwrap();
        assert_eq!(grid.width, 2);
        assert_eq!(grid.height, 2);
        assert_eq!(grid.get(0, 0), Some(500.0));
        assert_eq!(grid.get(1, 1), Some(530.0));
        assert!((grid.sample(0.0, 0.0) - 515.0).abs() < 1e-4);
    }

    #[test]
    fn pnoa_wms_and_catastro_wfs_builders_and_parser() {
        let bbox = BoundingBox::new(40.415, -3.705, 40.418, -3.701).unwrap();
        let mock = Arc::new(MockHttpTransport::new());
        mock.push_response(IGN_PNOA_WMS_BASE_URL, 200, vec![0x89, 0x50, 0x4E, 0x47]);

        let pnoa = PnoaWmsClient::with_transport(IGN_PNOA_WMS_BASE_URL, mock.clone());
        let tile = pnoa.fetch_orthophoto(&bbox, 512, 512, "image/png").unwrap();
        assert_eq!(tile.width, 512);
        assert_eq!(tile.data, vec![0x89, 0x50, 0x4E, 0x47]);

        let catastro_gml = r#"<?xml version="1.0" encoding="UTF-8"?>
        <wfs:FeatureCollection xmlns:wfs="http://www.opengis.net/wfs/2.0"
            xmlns:bu-ext2d="http://inspire.jrc.ec.europa.eu/schemas/bu-ext2d/4.0"
            xmlns:bu-base="http://inspire.jrc.ec.europa.eu/schemas/bu-base/4.0"
            xmlns:gml="http://www.opengis.net/gml/3.2">
          <wfs:member>
            <bu-ext2d:BuildingPart gml:id="ES.SDGC.BU.12345">
              <bu-ext2d:numberOfFloorsAboveGround>5</bu-ext2d:numberOfFloorsAboveGround>
              <bu-base:currentUse>residential</bu-base:currentUse>
              <bu-ext2d:geometry2D>
                <gml:Polygon>
                  <gml:exterior><gml:LinearRing>
                    <gml:posList>40.4160 -3.7040 40.4160 -3.7035 40.4164 -3.7035 40.4164 -3.7040 40.4160 -3.7040</gml:posList>
                  </gml:LinearRing></gml:exterior>
                </gml:Polygon>
              </bu-ext2d:geometry2D>
            </bu-ext2d:BuildingPart>
          </wfs:member>
        </wfs:FeatureCollection>"#;

        mock.push_response(CATASTRO_WFS_BASE_URL, 200, catastro_gml.as_bytes().to_vec());
        let catastro = CatastroWfsClient::with_transport(CATASTRO_WFS_BASE_URL, mock);
        let proj = LocalProjection::new(40.416, -3.7038).unwrap();
        assert!(
            catastro
                .build_get_feature_url(&bbox)
                .contains("TYPENAMES=bu:BuildingPart"),
            "the WFS only fills numberOfFloorsAboveGround on BuildingParts, got {}",
            catastro.build_get_feature_url(&bbox)
        );
        let buildings = catastro.fetch_building_parts(&bbox, &proj).unwrap();

        assert_eq!(buildings.len(), 1);
        assert_eq!(buildings[0].id, 12345);
        assert_eq!(buildings[0].levels, Some(5));
        assert!((buildings[0].height_m - 15.5).abs() < 0.01);
        assert_eq!(buildings[0].kind, "residential");
        assert_eq!(buildings[0].polygon.len(), 5);
    }

    #[test]
    fn catastro_building_uses_propagate_to_parts_by_reference_and_containment() {
        let proj = LocalProjection::new(40.416, -3.7038).unwrap();
        let gml = r#"<?xml version="1.0" encoding="ISO-8859-1"?>
        <gml:FeatureCollection xmlns:gml="http://www.opengis.net/gml/3.2"
            xmlns:bu-ext2d="http://inspire.jrc.ec.europa.eu/schemas/bu-ext2d/2.0"
            xmlns:bu-core2d="http://inspire.jrc.ec.europa.eu/schemas/bu-core2d/2.0"
            xmlns:base="urn:x-inspire:specification:gmlas:BaseTypes:3.2">
          <gml:featureMember>
            <bu-ext2d:Building gml:id="ES.SDGC.BU.19090A00100010">
              <bu-core2d:inspireId><base:Identifier><base:localId>19090A00100010</base:localId></base:Identifier></bu-core2d:inspireId>
              <bu-ext2d:geometry><bu-core2d:BuildingGeometry><bu-core2d:geometry><gml:Surface><gml:patches><gml:PolygonPatch><gml:exterior><gml:LinearRing>
                <gml:posList>40.4160 -3.7040 40.4160 -3.7035 40.4164 -3.7035 40.4164 -3.7040 40.4160 -3.7040</gml:posList>
              </gml:LinearRing></gml:exterior></gml:PolygonPatch></gml:patches></gml:Surface></bu-core2d:geometry></bu-core2d:BuildingGeometry></bu-ext2d:geometry>
              <bu-ext2d:currentUse>2_agriculture</bu-ext2d:currentUse>
            </bu-ext2d:Building>
          </gml:featureMember>
          <gml:featureMember>
            <bu-ext2d:Building gml:id="ES.SDGC.BU.19090A00100020">
              <bu-core2d:inspireId><base:Identifier><base:localId>19090A00100020</base:localId></base:Identifier></bu-core2d:inspireId>
              <bu-ext2d:geometry><bu-core2d:BuildingGeometry><bu-core2d:geometry><gml:Surface><gml:patches><gml:PolygonPatch><gml:exterior><gml:LinearRing>
                <gml:posList>40.4170 -3.7040 40.4170 -3.7035 40.4174 -3.7035 40.4174 -3.7040 40.4170 -3.7040</gml:posList>
              </gml:LinearRing></gml:exterior></gml:PolygonPatch></gml:patches></gml:Surface></bu-core2d:geometry></bu-core2d:BuildingGeometry></bu-ext2d:geometry>
              <bu-ext2d:currentUse>4_3_publicServices</bu-ext2d:currentUse>
            </bu-ext2d:Building>
          </gml:featureMember>
          <gml:featureMember>
            <bu-ext2d:BuildingPart gml:id="ES.SDGC.BU.19090A00100010_part1">
              <bu-core2d:inspireId><base:Identifier><base:localId>19090A00100010_part1</base:localId></base:Identifier></bu-core2d:inspireId>
              <bu-ext2d:numberOfFloorsAboveGround>0</bu-ext2d:numberOfFloorsAboveGround>
              <bu-ext2d:geometry><bu-core2d:BuildingGeometry><bu-core2d:geometry><gml:Surface><gml:patches><gml:PolygonPatch><gml:exterior><gml:LinearRing>
                <gml:posList>40.4161 -3.7039 40.4161 -3.7036 40.4163 -3.7036 40.4163 -3.7039 40.4161 -3.7039</gml:posList>
              </gml:LinearRing></gml:exterior></gml:PolygonPatch></gml:patches></gml:Surface></bu-core2d:geometry></bu-core2d:BuildingGeometry></bu-ext2d:geometry>
            </bu-ext2d:BuildingPart>
          </gml:featureMember>
          <gml:featureMember>
            <bu-ext2d:BuildingPart gml:id="ES.SDGC.BU.UNRELATED_PART">
              <bu-core2d:inspireId><base:Identifier><base:localId>UNRELATED_PART</base:localId></base:Identifier></bu-core2d:inspireId>
              <bu-ext2d:numberOfFloorsAboveGround>2</bu-ext2d:numberOfFloorsAboveGround>
              <bu-ext2d:geometry><bu-core2d:BuildingGeometry><bu-core2d:geometry><gml:Surface><gml:patches><gml:PolygonPatch><gml:exterior><gml:LinearRing>
                <gml:posList>40.4171 -3.7039 40.4171 -3.7036 40.4173 -3.7036 40.4173 -3.7039 40.4171 -3.7039</gml:posList>
              </gml:LinearRing></gml:exterior></gml:PolygonPatch></gml:patches></gml:Surface></bu-core2d:geometry></bu-core2d:BuildingGeometry></bu-ext2d:geometry>
            </bu-ext2d:BuildingPart>
          </gml:featureMember>
        </gml:FeatureCollection>"#;

        let parts = parse_catastro_gml(gml, &proj).unwrap();
        assert_eq!(parts.len(), 2, "only parts should be returned, not duplicate Buildings");
        assert_eq!(parts[0].kind, "2_agriculture");
        assert_eq!(parts[0].levels, Some(0));
        assert_eq!(parts[1].kind, "4_3_publicServices");
        assert_eq!(parts[1].levels, Some(2));
    }

    #[test]
    fn catastro_tile_data_fetches_uses_and_agricultural_parcels_including_latin1_comments() {
        let bbox = BoundingBox::new(40.415, -3.705, 40.418, -3.701).unwrap();
        let proj = LocalProjection::new(40.416, -3.7038).unwrap();
        let mock = Arc::new(MockHttpTransport::new());

        let bp_xml = r#"<?xml version="1.0" encoding="ISO-8859-1"?>
        <gml:FeatureCollection xmlns:gml="http://www.opengis.net/gml/3.2"
            xmlns:bu-ext2d="http://inspire.jrc.ec.europa.eu/schemas/bu-ext2d/2.0"
            xmlns:bu-core2d="http://inspire.jrc.ec.europa.eu/schemas/bu-core2d/2.0"
            xmlns:base="urn:x-inspire:specification:gmlas:BaseTypes:3.2">
          <gml:featureMember>
            <bu-ext2d:BuildingPart gml:id="ES.SDGC.BU.19090A00100010_part1">
              <bu-core2d:inspireId><base:Identifier><base:localId>19090A00100010_part1</base:localId></base:Identifier></bu-core2d:inspireId>
              <bu-ext2d:geometry><bu-core2d:BuildingGeometry><bu-core2d:geometry><gml:Surface><gml:patches><gml:PolygonPatch><gml:exterior><gml:LinearRing>
                <gml:posList>40.4161 -3.7039 40.4161 -3.7036 40.4163 -3.7036 40.4163 -3.7039 40.4161 -3.7039</gml:posList>
              </gml:LinearRing></gml:exterior></gml:PolygonPatch></gml:patches></gml:Surface></bu-core2d:geometry></bu-core2d:BuildingGeometry></bu-ext2d:geometry>
            </bu-ext2d:BuildingPart>
          </gml:featureMember>
        </gml:FeatureCollection>"#;

        let bu_xml = r#"<?xml version="1.0" encoding="ISO-8859-1"?>
        <gml:FeatureCollection xmlns:gml="http://www.opengis.net/gml/3.2"
            xmlns:bu-ext2d="http://inspire.jrc.ec.europa.eu/schemas/bu-ext2d/2.0"
            xmlns:bu-core2d="http://inspire.jrc.ec.europa.eu/schemas/bu-core2d/2.0"
            xmlns:base="urn:x-inspire:specification:gmlas:BaseTypes:3.2">
          <gml:featureMember>
            <bu-ext2d:Building gml:id="ES.SDGC.BU.19090A00100010">
              <bu-core2d:inspireId><base:Identifier><base:localId>19090A00100010</base:localId></base:Identifier></bu-core2d:inspireId>
              <bu-ext2d:geometry><bu-core2d:BuildingGeometry><bu-core2d:geometry><gml:Surface><gml:patches><gml:PolygonPatch><gml:exterior><gml:LinearRing>
                <gml:posList>40.4160 -3.7040 40.4160 -3.7035 40.4164 -3.7035 40.4164 -3.7040 40.4160 -3.7040</gml:posList>
              </gml:LinearRing></gml:exterior></gml:PolygonPatch></gml:patches></gml:Surface></bu-core2d:geometry></bu-core2d:BuildingGeometry></bu-ext2d:geometry>
              <bu-ext2d:currentUse>2_agriculture</bu-ext2d:currentUse>
            </bu-ext2d:Building>
          </gml:featureMember>
        </gml:FeatureCollection>"#;

        let mut cp_bytes = b"<?xml version=\"1.0\" encoding=\"ISO-8859-1\"?>\n<!--precisi\xf3n-->\n".to_vec();
        cp_bytes.extend_from_slice(
            br#"<FeatureCollection xmlns="http://www.opengis.net/wfs/2.0" xmlns:gml="http://www.opengis.net/gml/3.2" xmlns:cp="http://inspire.ec.europa.eu/schemas/cp/4.0">
              <member><cp:CadastralParcel gml:id="ES.SDGC.CP.19090A00100010">
                <cp:areaValue uom="m2">2400</cp:areaValue>
                <cp:nationalCadastralReference>19090A00100010</cp:nationalCadastralReference>
                <cp:geometry><gml:MultiSurface><gml:surfaceMember><gml:Surface><gml:patches><gml:PolygonPatch>
                  <gml:exterior><gml:LinearRing><gml:posList>40.4158 -3.7042 40.4158 -3.7033 40.4166 -3.7033 40.4166 -3.7042 40.4158 -3.7042</gml:posList></gml:LinearRing></gml:exterior>
                  <gml:interior><gml:LinearRing><gml:posList>40.4160 -3.7039 40.4160 -3.7037 40.4162 -3.7037 40.4162 -3.7039 40.4160 -3.7039</gml:posList></gml:LinearRing></gml:interior>
                </gml:PolygonPatch></gml:patches></gml:Surface></gml:surfaceMember></gml:MultiSurface></cp:geometry>
              </cp:CadastralParcel></member>
            </FeatureCollection>"#,
        );

        let client = CatastroWfsClient::with_transport(CATASTRO_WFS_BASE_URL, mock.clone());
        mock.push_response(client.build_get_feature_url(&bbox), 200, bp_xml.as_bytes().to_vec());
        mock.push_response(client.build_buildings_url(&bbox), 200, bu_xml.as_bytes().to_vec());
        mock.push_response(client.build_parcels_url(&bbox), 200, cp_bytes);

        let tile = client.fetch_tile_data(&bbox, &proj).unwrap();
        assert_eq!(tile.parts.len(), 1);
        assert_eq!(tile.parts[0].refcat.as_deref(), Some("19090A00100010"));
        assert_eq!(tile.parts[0].footprint.kind, "2_agriculture");
        assert_eq!(tile.parcels.len(), 1, "only exterior parcel ring is kept");
        assert_eq!(tile.parcels[0].refcat, "19090A00100010");
        assert_eq!(tile.parcels[0].area_m2, Some(2400.0));
    }

    use crate::providers::http::{HttpMethod, HttpResponse, HttpTransport};
    use crate::providers::osm::NoopSleeper;

    /// A WCS stand-in: answers any `GetCoverage` with an ASCII grid of a smooth plane sampled at
    /// nodes that sit on multiples of `cell_deg` (so neighbouring tiles share exact nodes), and
    /// answers `503` for the URLs that match a failure plan.
    struct FakeIgnServer {
        cell_deg: f64,
        requests: Mutex<Vec<String>>,
        /// URL substring and how many more times it must answer `503`.
        fail_plan: Mutex<Vec<(String, u32)>>,
    }

    impl FakeIgnServer {
        fn new(cell_deg: f64) -> Self {
            Self {
                cell_deg,
                requests: Mutex::new(Vec::new()),
                fail_plan: Mutex::new(Vec::new()),
            }
        }

        fn fail(&self, pattern: &str, times: u32) {
            self.fail_plan
                .lock()
                .unwrap()
                .push((pattern.to_string(), times));
        }

        fn requests(&self) -> Vec<String> {
            self.requests.lock().unwrap().clone()
        }
    }

    /// The elevation the fake server reports at `(lat, lon)`: a plane, so bilinear samples of two
    /// tiles must agree wherever they overlap.
    fn plane_elevation(lat: f64, lon: f64) -> f64 {
        100.0 + 1000.0 * (lat - 40.15) + 500.0 * (lon + 5.9)
    }

    /// Reads one `SUBSET=<axis>(lo,hi)` pair out of a GetCoverage URL.
    fn subset_pair(url: &str, axis: &str) -> (f64, f64) {
        let marker = format!("SUBSET={axis}(");
        let start = url.find(&marker).expect("subset in url") + marker.len();
        let inner = &url[start..];
        let inner = &inner[..inner.find(')').unwrap()];
        let mut parts = inner.split(',').map(|v| v.parse::<f64>().unwrap());
        (parts.next().unwrap(), parts.next().unwrap())
    }

    impl HttpTransport for FakeIgnServer {
        fn request(
            &self,
            _method: HttpMethod,
            url: &str,
            _body: Option<&[u8]>,
            _headers: &[(&str, &str)],
        ) -> Result<HttpResponse> {
            self.requests.lock().unwrap().push(url.to_string());
            {
                let mut plan = self.fail_plan.lock().unwrap();
                if let Some(entry) = plan
                    .iter_mut()
                    .find(|(pattern, left)| *left > 0 && url.contains(pattern.as_str()))
                {
                    entry.1 -= 1;
                    return Ok(HttpResponse {
                        status: 503,
                        body: b"<ows:ExceptionReport><ows:Exception><ows:ExceptionText>busy</ows:ExceptionText></ows:Exception></ows:ExceptionReport>".to_vec(),
                        headers: Vec::new(),
                    });
                }
            }
            let (lon_lo, lon_hi) = subset_pair(url, "Long");
            let (lat_lo, lat_hi) = subset_pair(url, "Lat");
            let cell = self.cell_deg;
            let c0 = (lon_lo / cell).ceil() as i64;
            let c1 = (lon_hi / cell).floor() as i64;
            let r0 = (lat_lo / cell).ceil() as i64;
            let r1 = (lat_hi / cell).floor() as i64;
            let mut text = format!(
                "ncols {}\nnrows {}\nxllcenter {}\nyllcenter {}\ncellsize {}\nNODATA_value -9999\n",
                c1 - c0 + 1,
                r1 - r0 + 1,
                c0 as f64 * cell,
                r0 as f64 * cell,
                cell
            );
            for row in (r0..=r1).rev() {
                let values: Vec<String> = (c0..=c1)
                    .map(|col| {
                        format!(
                            "{:.4}",
                            plane_elevation(row as f64 * cell, col as f64 * cell)
                        )
                    })
                    .collect();
                text.push_str(&values.join(" "));
                text.push('\n');
            }
            Ok(HttpResponse {
                status: 200,
                body: text.into_bytes(),
                headers: Vec::new(),
            })
        }
    }

    /// The 18.6 km box from the field test, north-west corner first.
    fn field_box() -> BoundingBox {
        BoundingBox::new(40.1650, -5.6290, 40.2060, -5.4120).unwrap()
    }

    fn test_proj() -> LocalProjection {
        LocalProjection::new(40.1855, -5.5132).unwrap()
    }

    #[test]
    fn lattice_tiles_cover_the_box_on_fixed_edges_north_west_first() {
        let tiles = mdt_lattice_tiles(&field_box()).unwrap();
        // 0.25° of longitude (five tiles) by 0.10° of latitude (two tiles).
        assert_eq!(tiles.len(), 10);
        assert!((tiles[0].max_lat - 40.25).abs() < 1e-9);
        assert!((tiles[0].min_lon - (-5.65)).abs() < 1e-9);
        for tile in &tiles {
            for edge in [tile.min_lat, tile.max_lat, tile.min_lon, tile.max_lon] {
                let steps = edge / IGN_MDT_TILE_DEG;
                assert!(
                    (steps - steps.round()).abs() < 1e-6,
                    "edge {edge} is off the lattice"
                );
            }
        }
        let field = field_box();
        assert!(tiles
            .iter()
            .any(|t| t.contains(field.min_lat + 1e-6, field.min_lon + 1e-6)));
        assert!(tiles
            .iter()
            .any(|t| t.contains(field.max_lat - 1e-6, field.max_lon - 1e-6)));
    }

    #[test]
    fn a_forty_kilometre_diagonal_stage_fits_the_tile_budget() {
        // 0.24° × 0.18° that straddles the lattice: six rows by five columns of tiles.
        let stage = BoundingBox::new(42.4120, -3.4300, 42.6630, -3.2310).unwrap();
        let tiles = mdt_lattice_tiles(&stage).expect("un tramo de 40 km cabe en el presupuesto");
        assert_eq!(tiles.len(), 30);
    }

    #[test]
    fn a_box_too_big_for_the_tile_budget_fails_with_a_message() {
        let huge = BoundingBox::new(39.5, -2.5, 41.0, -1.0).unwrap();
        let err = mdt_lattice_tiles(&huge).unwrap_err();
        assert!(err.to_string().contains("IGN terrain tiles"), "{err}");
    }

    #[test]
    fn big_box_is_cut_into_lattice_tiles_and_stitched_without_seams() {
        let server = Arc::new(FakeIgnServer::new(0.001));
        let client = IgnWcsClient::with_transport_and_cache(IGN_WCS_BASE_URL, server.clone(), None)
            .with_sleeper(Arc::new(NoopSleeper));
        let bbox = field_box();
        let proj = test_proj();

        let out = client
            .fetch_elevation_cached(&bbox, &proj, IgnMdtDataset::Mdt05, IgnGridFormat::GeoTiff)
            .unwrap();

        let requests = server.requests();
        assert_eq!(requests.len(), 10, "one request per tile");
        for url in &requests {
            let (lon_lo, lon_hi) = subset_pair(url, "Long");
            let (lat_lo, lat_hi) = subset_pair(url, "Lat");
            assert!(
                (lon_hi - lon_lo - IGN_MDT_REQUEST_SPAN_DEG).abs() < 1e-6
                    && (lat_hi - lat_lo - IGN_MDT_REQUEST_SPAN_DEG).abs() < 1e-6,
                "{url}"
            );
        }
        let tally = out.tiles.expect("tiled fetch reports its tally");
        assert_eq!(tally.total, 10);
        assert_eq!(tally.cached, 0);
        assert_eq!(tally.retries, 0);
        // Grid convergence rotates neighbouring tiles by a few millirradians: centimeters, not zero.
        assert!(tally.seam_max_m < 0.1, "seam gap {}", tally.seam_max_m);
        assert!(!out.cache_hit);

        // The stitched grid covers the box (and its margin, as far as the tiles reach) and
        // reproduces the plane inside it.
        let [x0, z0, x1, z1] = out.data.bounds_local();
        let [nw_x, nw_z] = proj.project(bbox.max_lat, bbox.min_lon);
        let [se_x, se_z] = proj.project(bbox.min_lat, bbox.max_lon);
        let m = IGN_MDT_CROP_MARGIN_M;
        assert!(x0 <= nw_x, "left edge {x0} does not reach the box {nw_x}");
        assert!(z0 <= nw_z, "top edge {z0} does not reach the box {nw_z}");
        assert!(x1 >= se_x, "right edge {x1} does not reach the box {se_x}");
        assert!(z1 >= se_z, "bottom edge {z1} does not reach the box {se_z}");
        assert!(x0 > nw_x - m - 2.0 * out.data.cell_size_x, "left {x0} vs {nw_x}");
        assert!(z0 > nw_z - m - 2.0 * out.data.cell_size_z, "top {z0} vs {nw_z}");
        assert!(x1 < se_x + m + 2.0 * out.data.cell_size_x, "right {x1} vs {se_x}");
        assert!(z1 < se_z + m + 2.0 * out.data.cell_size_z, "bottom {z1} vs {se_z}");
        let (lat, lon) = (40.19, -5.50);
        let [x, z] = proj.project(lat, lon);
        let sampled = f64::from(out.data.sample(x, z));
        assert!(
            (sampled - plane_elevation(lat, lon)).abs() < 0.05,
            "{sampled}"
        );
    }

    #[test]
    fn a_tile_that_fails_twice_is_retried_and_the_box_still_comes_back() {
        let server = Arc::new(FakeIgnServer::new(0.001));
        server.fail("Long(-5.655000,", 2);
        let client = IgnWcsClient::with_transport_and_cache(IGN_WCS_BASE_URL, server.clone(), None)
            .with_sleeper(Arc::new(NoopSleeper));

        let out = client
            .fetch_elevation_cached(
                &field_box(),
                &test_proj(),
                IgnMdtDataset::Mdt05,
                IgnGridFormat::GeoTiff,
            )
            .unwrap();

        let tally = out.tiles.unwrap();
        assert_eq!(tally.retries, 2);
        assert_eq!(server.requests().len(), 12, "10 tiles plus two retries");
    }

    #[test]
    fn a_tile_that_keeps_failing_fails_the_whole_box_and_says_how_many() {
        let server = Arc::new(FakeIgnServer::new(0.001));
        server.fail("Long(-5.655000,", 100);
        let client = IgnWcsClient::with_transport_and_cache(IGN_WCS_BASE_URL, server.clone(), None)
            .with_sleeper(Arc::new(NoopSleeper));

        let err = client
            .fetch_elevation_cached(
                &field_box(),
                &test_proj(),
                IgnMdtDataset::Mdt05,
                IgnGridFormat::GeoTiff,
            )
            .unwrap_err();

        let text = err.to_string();
        assert!(text.contains("2 de 10 teselas"), "{text}");
        assert!(text.contains("busy"), "{text}");
        // Each failing tile was tried three times and no more.
        assert_eq!(server.requests().len(), 10 + 2 * 2);
    }

    #[test]
    fn a_moved_box_reuses_the_tiles_it_shares_with_the_cache() {
        let tmp = tempfile::tempdir().unwrap();
        let server = Arc::new(FakeIgnServer::new(0.001));
        let cache = ElevationDiskCache::new(tmp.path(), None);
        let client = IgnWcsClient::with_transport_and_cache(
            IGN_WCS_BASE_URL,
            server.clone(),
            Some(cache.clone()),
        )
        .with_sleeper(Arc::new(NoopSleeper));
        let proj = test_proj();

        let first = client
            .fetch_elevation_cached(
                &field_box(),
                &proj,
                IgnMdtDataset::Mdt05,
                IgnGridFormat::GeoTiff,
            )
            .unwrap();
        assert_eq!(first.tiles.unwrap().cached, 0);
        assert_eq!(
            mdt_tile_coverage(&field_box(), IgnMdtDataset::Mdt05, &cache).unwrap(),
            (10, 10)
        );

        // Shifted east: lattice columns -111 to -108 instead of -113 to -109; six tiles are shared.
        let moved = BoundingBox::new(40.1650, -5.5500, 40.2060, -5.3500).unwrap();
        assert_eq!(
            mdt_tile_coverage(&moved, IgnMdtDataset::Mdt05, &cache).unwrap(),
            (8, 6)
        );
        let before = server.requests().len();
        let second = client
            .fetch_elevation_cached(&moved, &proj, IgnMdtDataset::Mdt05, IgnGridFormat::GeoTiff)
            .unwrap();
        let tally = second.tiles.unwrap();
        assert_eq!(tally.total, 8);
        assert_eq!(tally.cached, 6);
        assert_eq!(
            server.requests().len() - before,
            2,
            "only the two new tiles are asked"
        );
        assert!(!second.cache_hit);
    }

    #[test]
    fn cropping_keeps_the_nodes_inside_the_bounds_and_refuses_a_sliver() {
        let grid = ElevationGrid::from_fn(10, 10, 0.0, 0.0, 1.0, 1.0, |x, z| (x + 10.0 * z) as f32)
            .unwrap();
        let cropped = crop_elevation_grid(&grid, [2.0, 3.0, 5.0, 6.0]).unwrap();
        assert_eq!((cropped.width, cropped.height), (4, 4));
        assert_eq!((cropped.origin_x, cropped.origin_z), (2.0, 3.0));
        assert_eq!(cropped.get(0, 0), Some(32.0));
        assert_eq!(cropped.get(3, 3), Some(65.0));
        assert!(crop_elevation_grid(&grid, [4.0, 4.0, 4.0, 9.0]).is_err());
    }

    #[test]
    fn stitching_accepts_tiles_that_agree_and_names_the_gap_when_they_do_not() {
        // Two 3×3 tiles of 1 m cells, sharing the column at x = 2.
        let left = ElevationGrid::new(3, 3, 0.0, 0.0, 1.0, 1.0, vec![10.0; 9], None).unwrap();
        let agree = ElevationGrid::new(3, 3, 2.0, 0.0, 1.0, 1.0, vec![10.5; 9], None).unwrap();
        let (grid, gap) = stitch_elevation_tiles(&[left.clone(), agree], 2.0).unwrap();
        assert_eq!((grid.width, grid.height), (5, 3));
        assert!((gap - 0.5).abs() < 1e-6);
        assert!((grid.get(4, 2).unwrap() - 10.5).abs() < 1e-6);

        let disagree = ElevationGrid::new(3, 3, 2.0, 0.0, 1.0, 1.0, vec![20.0; 9], None).unwrap();
        let err = stitch_elevation_tiles(&[left, disagree], 2.0).unwrap_err();
        assert!(err.to_string().contains("10.00 m"), "{err}");
    }

    /// A little-endian float32 GeoTIFF whose first pixel's outer north-west corner is
    /// `(north, west)`, with the `GTRasterTypeGeoKey` the service writes: 1 = area, 2 = point.
    fn fake_tile_tiff(
        width: u32,
        height: u32,
        cell: f64,
        north: f64,
        west: f64,
        values: &[f32],
        raster_type: Option<u16>,
    ) -> Vec<u8> {
        let entries = if raster_type.is_some() { 10u32 } else { 9 };
        let mut body = 8 + 2 + entries * 12 + 4;
        let scale_off = body;
        body += 24;
        let tie_off = body;
        body += 48;
        let key_off = body;
        if raster_type.is_some() {
            body += 16;
        }
        let data_off = body;

        let mut buf = Vec::<u8>::new();
        buf.extend_from_slice(b"II");
        buf.extend_from_slice(&42u16.to_le_bytes());
        buf.extend_from_slice(&8u32.to_le_bytes());
        buf.extend_from_slice(&(entries as u16).to_le_bytes());
        let entry = |buf: &mut Vec<u8>, tag: u16, ftype: u16, count: u32, value: u32| {
            buf.extend_from_slice(&tag.to_le_bytes());
            buf.extend_from_slice(&ftype.to_le_bytes());
            buf.extend_from_slice(&count.to_le_bytes());
            buf.extend_from_slice(&value.to_le_bytes());
        };
        entry(&mut buf, 256, 4, 1, width);
        entry(&mut buf, 257, 4, 1, height);
        entry(&mut buf, 258, 3, 1, 32);
        entry(&mut buf, 259, 3, 1, 1);
        entry(&mut buf, 273, 4, 1, data_off);
        entry(&mut buf, 279, 4, 1, width * height * 4);
        entry(&mut buf, 339, 3, 1, 3);
        entry(&mut buf, 33550, 12, 3, scale_off);
        entry(&mut buf, 33922, 12, 6, tie_off);
        if raster_type.is_some() {
            entry(&mut buf, 34735, 3, 8, key_off);
        }
        buf.extend_from_slice(&0u32.to_le_bytes());
        assert_eq!(buf.len(), scale_off as usize);
        for v in [cell, cell, 0.0f64] {
            buf.extend_from_slice(&v.to_le_bytes());
        }
        assert_eq!(buf.len(), tie_off as usize);
        for v in [0.0f64, 0.0, 0.0, west, north, 0.0] {
            buf.extend_from_slice(&v.to_le_bytes());
        }
        if let Some(kind) = raster_type {
            assert_eq!(buf.len(), key_off as usize);
            for v in [1u16, 1, 0, 1, 1025, 0, 1, kind] {
                buf.extend_from_slice(&v.to_le_bytes());
            }
        }
        assert_eq!(buf.len(), data_off as usize);
        for v in values {
            buf.extend_from_slice(&v.to_le_bytes());
        }
        buf
    }

    #[test]
    fn the_mdt_tile_puts_its_first_sample_half_a_cell_inside_the_tiepoint() {
        let cell = IGN_MDT_NATIVE_PIXEL_DEG;
        let values: Vec<f32> = (0..9).map(|i| 1000.0 + i as f32).collect();

        // PixelIsArea, what the service writes: the tiepoint is the outer corner of the first cell.
        let area = fake_tile_tiff(3, 3, cell, 40.25, -5.65, &values, Some(1));
        let raster = parse_mdt_tile(&area).unwrap();
        assert!((raster.west - (-5.65 + 0.5 * cell)).abs() < 1e-12, "{}", raster.west);
        assert!((raster.north - (40.25 - 0.5 * cell)).abs() < 1e-12, "{}", raster.north);
        assert_eq!(raster.value(0, 0), Some(1000.0));
        let (lat, lon) = raster.node_degrees(1, 1);
        assert!((lat - (40.25 - 1.5 * cell)).abs() < 1e-12, "{lat}");
        assert!((lon - (-5.65 + 1.5 * cell)).abs() < 1e-12, "{lon}");
        assert_eq!(raster.sample(lat, lon), Some(1004.0));

        // PixelIsPoint: the tiepoint already is the centre of the first sample.
        let point = fake_tile_tiff(3, 3, cell, 40.25, -5.65, &values, Some(2));
        let raster = parse_mdt_tile(&point).unwrap();
        assert!((raster.west + 5.65).abs() < 1e-12, "{}", raster.west);
        assert!((raster.north - 40.25).abs() < 1e-12, "{}", raster.north);
        assert_eq!(raster.sample(40.25, -5.65), Some(1000.0));

        // Without the key, GeoTIFF's default is PixelIsArea.
        let bare = fake_tile_tiff(3, 3, cell, 40.25, -5.65, &values, None);
        let raster = parse_mdt_tile(&bare).unwrap();
        assert!((raster.west - (-5.65 + 0.5 * cell)).abs() < 1e-12);
    }

    #[test]
    fn a_tile_request_is_a_whole_number_of_native_cells_centred_on_its_tile() {
        // The server re-grids every request on a lattice anchored at its north-west corner, so the
        // span has to be an exact number of native cells for neighbouring tiles to share samples.
        let cells = IGN_MDT_REQUEST_SPAN_DEG / IGN_MDT_NATIVE_PIXEL_DEG;
        assert!((cells - cells.round()).abs() < 1e-9, "{cells}");
        assert!((cells - 1332.0).abs() < 1e-9, "{cells}");
        let step = IGN_MDT_TILE_DEG / IGN_MDT_NATIVE_PIXEL_DEG;
        assert!((step - step.round()).abs() < 1e-9, "{step}");

        let tile = mdt_lattice_tiles(&field_box()).unwrap()[0];
        let request = mdt_tile_request(&tile).unwrap();
        assert!(
            (request.max_lon - request.min_lon - IGN_MDT_REQUEST_SPAN_DEG).abs() < 1e-9,
            "{}",
            request.max_lon - request.min_lon
        );
        assert!(
            (request.max_lat - request.min_lat - IGN_MDT_REQUEST_SPAN_DEG).abs() < 1e-9,
            "{}",
            request.max_lat - request.min_lat
        );
        assert!((request.min_lon - (tile.min_lon - IGN_MDT_REQUEST_MARGIN_DEG)).abs() < 1e-12);
        assert!((request.max_lat - (tile.max_lat + IGN_MDT_REQUEST_MARGIN_DEG)).abs() < 1e-12);
    }

    /// A surface that is bilinear in lat/lon, so a bilinear read of it is exact.
    fn synthetic_surface(lat: f64, lon: f64) -> f64 {
        let (north, east) = (40.25 - lat, lon + 5.65);
        800.0 + 4000.0 * north + 2500.0 * east + 9000.0 * north * east
    }

    /// One synthetic tile on the given lattice, with `shift` added to every sample.
    fn synthetic_tile(west: f64, north: f64, cells: usize, cell: f64, shift: f32) -> GeoRaster {
        let mut values = Vec::with_capacity(cells * cells);
        for row in 0..cells {
            for col in 0..cells {
                let lat = north - row as f64 * cell;
                let lon = west + col as f64 * cell;
                values.push(synthetic_surface(lat, lon) as f32 + shift);
            }
        }
        GeoRaster::new(west, north, cell, cell, cells, cells, values, None).unwrap()
    }

    /// The lon/lat box that covers a set of tiles, with no margin.
    fn tiles_bounds(tiles: &[GeoRaster]) -> BoundingBox {
        let mut min_lat = f64::INFINITY;
        let mut min_lon = f64::INFINITY;
        let mut max_lat = f64::NEG_INFINITY;
        let mut max_lon = f64::NEG_INFINITY;
        for tile in tiles {
            let [s, w, n, e] = tile.cell_bounds_degrees();
            min_lat = min_lat.min(s);
            min_lon = min_lon.min(w);
            max_lat = max_lat.max(n);
            max_lon = max_lon.max(e);
        }
        BoundingBox::new(min_lat, min_lon, max_lat, max_lon).unwrap()
    }

    #[test]
    fn neighbouring_tiles_on_the_wcs_lattice_stitch_without_a_seam() {
        // Four tiles of the same lattice the service uses, laid out like the block a box asks for:
        // 70 cells wide, neighbours 50 cells apart, so each pair shares 20 cells of the same samples.
        let cell = 0.001;
        let step = 50.0 * cell;
        let east = synthetic_tile(-5.65 + step, 40.25, 70, cell, 0.0);
        let west = synthetic_tile(-5.65, 40.25, 70, cell, 0.0);
        let south_east = synthetic_tile(-5.65 + step, 40.25 - step, 70, cell, 0.0);
        let south = synthetic_tile(-5.65, 40.25 - step, 70, cell, 0.0);
        let tiles = vec![west, east, south, south_east];
        let proj = LocalProjection::new(40.22, -5.60).unwrap();

        let bounds = tiles_bounds(&tiles);
        let (grid, seam) = stitch_mdt_tiles(&tiles, &proj, &bounds, 2.0).unwrap();
        assert!(seam < 0.01, "seam {seam} m");
        assert!(grid.width > 100 && grid.height > 100, "{}x{}", grid.width, grid.height);

        // The stitched grid holds the surface the tiles hold, seam cells included. The outermost
        // nodes sit on the tiles' edge, where the read clamps to the outer sample, so they are
        // checked a couple of cells in.
        for (col, row) in [
            (2, 2),
            (grid.width - 3, 2),
            (2, grid.height - 3),
            (grid.width / 2, grid.height / 2),
        ] {
            let x = grid.origin_x + col as f64 * grid.cell_size_x;
            let z = grid.origin_z + row as f64 * grid.cell_size_z;
            let (lat, lon) = proj.unproject(x, z);
            let expected = synthetic_surface(lat, lon) as f32;
            let got = grid.get(col, row).expect("node stitched");
            assert!((got - expected).abs() < 0.05, "({col},{row}): {got} vs {expected}");
        }
    }

    #[test]
    fn tiles_that_disagree_fail_the_seam_check_instead_of_hiding_it() {
        let cell = 0.001;
        let step = 50.0 * cell;
        let west = synthetic_tile(-5.65, 40.25, 70, cell, 0.0);
        let shifted = synthetic_tile(-5.65 + step, 40.25, 70, cell, 30.0);
        let tiles = vec![west, shifted];
        let proj = LocalProjection::new(40.22, -5.60).unwrap();
        let err = stitch_mdt_tiles(&tiles, &proj, &tiles_bounds(&tiles), 2.0).unwrap_err();
        assert!(err.to_string().contains("no coinciden en el borde"), "{err}");
        assert!(err.to_string().contains("30.00 m"), "{err}");
    }

    #[test]
    fn a_cached_tile_keeps_its_geographic_lattice() {
        let tmp = tempfile::tempdir().unwrap();
        let cache = ElevationDiskCache::new(tmp.path(), None);
        let tile = synthetic_tile(-5.65, 40.25, 8, IGN_MDT_NATIVE_PIXEL_DEG, 0.0);
        cache.put_raster("spain_ign_test", &tile).unwrap();
        let back = cache.get_raster("spain_ign_test").expect("cached tile");
        assert_eq!((back.width, back.height), (tile.width, tile.height));
        assert_eq!(back.elevations, tile.elevations);
        // Every edge, both axes: a latitude in a longitude's place would still round-trip.
        for (cached, original) in back
            .cell_bounds_degrees()
            .iter()
            .zip(tile.cell_bounds_degrees().iter())
        {
            assert!((cached - original).abs() < 1e-12, "{cached} vs {original}");
        }
        assert!((back.west - tile.west).abs() < 1e-13, "{}", back.west - tile.west);
        assert!((back.north - tile.north).abs() < 1e-12);
        assert!((back.d_lon - tile.d_lon).abs() < 1e-14);
        assert!((back.d_lat - tile.d_lat).abs() < 1e-14);
    }

    /// Needs the real IGN service: run with `cargo test -- --ignored`.
    #[test]
    #[ignore = "network: real IGN WCS for an 18.6 km box"]
    fn real_ign_mdt05_for_the_field_box_comes_back_at_about_5_m() {
        let cache = tempfile::tempdir().unwrap();
        let disk = ElevationDiskCache::new(cache.path(), None);
        let client = IgnWcsClient::with_transport_and_cache(
            IGN_WCS_BASE_URL,
            Arc::new(CurlHttpTransport::default()),
            Some(disk),
        );
        let fetch = || {
            client
                .fetch_elevation_cached(
                    &field_box(),
                    &test_proj(),
                    IgnMdtDataset::Mdt05,
                    IgnGridFormat::GeoTiff,
                )
                .unwrap()
        };

        let started = std::time::Instant::now();
        let out = fetch();
        let elapsed = started.elapsed();
        let tally = out.tiles.unwrap();
        assert_eq!(tally.total, 10);
        assert_eq!(tally.cached, 0);
        assert!(
            out.data.cell_size_x > 2.0 && out.data.cell_size_x < 7.0,
            "{}",
            out.data.cell_size_x
        );
        assert!(
            out.data.cell_size_z > 2.0 && out.data.cell_size_z < 7.0,
            "{}",
            out.data.cell_size_z
        );
        // Tiles on the shared lattice hold the same samples: the seam is the last bits of the
        // interpolation, not meters.
        assert!(tally.seam_max_m < 0.05, "seam {:.3} m", tally.seam_max_m);
        eprintln!(
            "MDT05 field box: {}x{} cells, cell {:.3} x {:.3} m, seam {:.4} m, {} teselas, {:.1} s",
            out.data.width,
            out.data.height,
            out.data.cell_size_x,
            out.data.cell_size_z,
            tally.seam_max_m,
            tally.total,
            elapsed.as_secs_f64()
        );

        // The same box read back from disk keeps the lattice: same size, same cells, same seam.
        let again = fetch();
        let again_tally = again.tiles.unwrap();
        assert_eq!(again_tally.cached, 10);
        assert!(again.cache_hit);
        assert_eq!(
            (again.data.width, again.data.height),
            (out.data.width, out.data.height)
        );
        assert!((again.data.cell_size_x - out.data.cell_size_x).abs() < 1e-6);
        assert!((again.data.cell_size_z - out.data.cell_size_z).abs() < 1e-6);
        assert!(again_tally.seam_max_m < 0.05, "seam {:.3} m", again_tally.seam_max_m);
        let [x0, z0, _, _] = again.data.bounds_local();
        let [ox0, oz0, _, _] = out.data.bounds_local();
        assert!((x0 - ox0).abs() < 0.01 && (z0 - oz0).abs() < 0.01, "{x0} {ox0} {z0} {oz0}");
        eprintln!(
            "MDT05 field box from disk: {}x{} cells, seam {:.4} m",
            again.data.width, again.data.height, again_tally.seam_max_m
        );
    }
}
