// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 TerraCorsa Contributors

//! Extensible regional and global geospatial providers.

use std::io::Cursor;
use std::sync::Arc;

use crate::error::{GeoError, Result};
use crate::proj::LocalProjection;
use crate::providers::cache::{ElevationDiskCache, FetchOutcome, TileTally};
use crate::providers::http::{CurlHttpTransport, HttpTransport};
use crate::providers::manifest::{
    load_builtin_manifests, CapabilityKind, CapabilitySpec, ProviderManifest,
};
use crate::providers::registry::{
    reject_empty_relief, DeclarativeElevationProvider, ProviderCatalog,
};
use crate::providers::scheduler::{HostPolicy, HostScheduler};
use crate::providers::spain::{
    stitch_mdt_tiles, IgnGridFormat, IgnMdtDataset, IgnWcsClient,
};
use crate::types::{BoundingBox, ElevationGrid, GeoRaster, LandCoverKind, LandCoverZone};

fn builtin_manifest(id: &str) -> Option<ProviderManifest> {
    load_builtin_manifests()
        .ok()?
        .into_iter()
        .find(|m| m.id == id)
}

/// Extensible provider trait for regional/national/global DEM, imagery, and land cover sources.
pub trait GeoProvider: Send + Sync {
    /// Machine identifier (e.g., `"spain-ign"`, `"france-ign"`, `"global-fallback"`).
    fn id(&self) -> &str;
    /// Human-readable provider name.
    fn name(&self) -> &str;
    /// Geographic coverage description.
    fn region_label(&self) -> &str;
    /// Selection priority (higher wins when multiple providers cover a bounding box).
    fn priority(&self) -> u8;
    /// Returns `true` if this provider covers the given bounding box.
    fn supports_bbox(&self, bbox: &BoundingBox) -> bool;
    /// Nominal DEM ground sampling distance in meters.
    fn dem_resolution_m(&self) -> f64;
    /// Cell to ask for when the box is the wide surroundings of the stage and not the stage, or
    /// `None` when this source is not to be asked for them.
    fn wide_area_resolution_m(&self) -> Option<f64> {
        Some(5.0)
    }
    /// Fetches a local-meter [`ElevationGrid`] for `bbox` projected via `proj`.
    fn fetch_elevation(
        &self,
        bbox: &BoundingBox,
        proj: &LocalProjection,
        target_resolution_m: f64,
    ) -> Result<ElevationGrid>;
    /// Fetches a local-meter [`ElevationGrid`] and reports whether it hit the local disk cache.
    fn fetch_elevation_cached(
        &self,
        bbox: &BoundingBox,
        proj: &LocalProjection,
        target_resolution_m: f64,
    ) -> Result<FetchOutcome<ElevationGrid>> {
        let grid = self.fetch_elevation(bbox, proj, target_resolution_m)?;
        Ok(FetchOutcome {
            data: grid,
            cache_hit: false,
            source: self.id().to_string(),
            tiles: None,
        })
    }
    /// Optional regional land cover polygons (defaults to empty if derived from OSM/WorldCover elsewhere).
    fn fetch_land_cover(
        &self,
        _bbox: &BoundingBox,
        _proj: &LocalProjection,
    ) -> Result<Vec<LandCoverZone>> {
        Ok(Vec::new())
    }
}

/// High-precision Spain provider (IGN MDT05 + PNOA + Catastro), configured from `providers/es/ign.toml`.
pub struct SpainIgnProvider {
    manifest: ProviderManifest,
    wcs: IgnWcsClient,
}

impl SpainIgnProvider {
    pub fn new() -> Self {
        let manifest = builtin_manifest("spain-ign").expect("built-in spain-ign manifest");
        let wcs = IgnWcsClient::new();
        Self { manifest, wcs }
    }

    pub fn with_transport(transport: Arc<dyn HttpTransport>) -> Self {
        Self::with_transport_and_cache(transport, None)
    }

    pub fn with_transport_and_cache(
        transport: Arc<dyn HttpTransport>,
        cache: Option<ElevationDiskCache>,
    ) -> Self {
        let manifest = builtin_manifest("spain-ign").expect("built-in spain-ign manifest");
        let base_url = manifest
            .capability(CapabilityKind::Elevation)
            .map(|c| c.url.as_str())
            .unwrap_or(crate::providers::spain::IGN_WCS_BASE_URL);
        Self {
            wcs: IgnWcsClient::with_transport_and_cache(base_url, transport, cache),
            manifest,
        }
    }

    pub fn with_scheduler(mut self, scheduler: Arc<HostScheduler>) -> Self {
        self.wcs = self.wcs.with_scheduler(scheduler);
        self
    }

    /// Sets how the relief client waits between tile attempts and how many it makes. A lookup
    /// whose transport cannot answer passes a sleeper that does not sleep and a single attempt:
    /// otherwise each tile spends a second and three more waiting for nobody.
    pub fn with_retry_policy(
        mut self,
        sleeper: Arc<dyn crate::providers::osm::Sleeper>,
        attempts: u32,
    ) -> Self {
        self.wcs = self.wcs.with_sleeper(sleeper).with_tile_attempts(attempts);
        self
    }

    pub fn in_spain_envelope(lat: f64, lon: f64) -> bool {
        if let Some(manifest) = builtin_manifest("spain-ign") {
            return manifest.coverage.contains_point(lat, lon);
        }
        let mainland_balearic = (35.8..=43.85).contains(&lat)
            && (-9.4..=4.4).contains(&lon)
            && !(lat > 42.85 && lon > 0.8)
            && !(lat > 43.4 && lon > -1.78);
        let canaries = (27.5..=29.5).contains(&lat) && (-18.3..=-13.3).contains(&lon);
        mainland_balearic || canaries
    }
}

impl Default for SpainIgnProvider {
    fn default() -> Self {
        Self::new()
    }
}

impl GeoProvider for SpainIgnProvider {
    fn id(&self) -> &str {
        &self.manifest.id
    }

    fn name(&self) -> &str {
        &self.manifest.name
    }

    fn region_label(&self) -> &str {
        self.manifest.effective_region_label()
    }

    fn priority(&self) -> u8 {
        self.manifest.priority
    }

    fn supports_bbox(&self, bbox: &BoundingBox) -> bool {
        self.manifest.coverage.supports_bbox(bbox)
    }

    fn dem_resolution_m(&self) -> f64 {
        self.manifest
            .capability(CapabilityKind::Elevation)
            .map(|c| c.resolution_m)
            .unwrap_or(5.0)
    }

    fn fetch_elevation(
        &self,
        bbox: &BoundingBox,
        proj: &LocalProjection,
        target_resolution_m: f64,
    ) -> Result<ElevationGrid> {
        self.fetch_elevation_cached(bbox, proj, target_resolution_m)
            .map(|o| o.data)
    }

    fn fetch_elevation_cached(
        &self,
        bbox: &BoundingBox,
        proj: &LocalProjection,
        target_resolution_m: f64,
    ) -> Result<FetchOutcome<ElevationGrid>> {
        if !self.supports_bbox(bbox) {
            return Err(GeoError::UnsupportedRegion(
                "bbox outside Spain IGN coverage".into(),
            ));
        }
        let outcome = self.fetch_mdt(bbox, proj, target_resolution_m)?;
        reject_empty_relief(&outcome.data, self.name())?;
        Ok(outcome)
    }
}

impl SpainIgnProvider {
    /// Always the decimal format: a build that fell back to the GeoTIFF would come out in steps of
    /// one metre without anybody being told. The service has no grid finer than 5 m, and the 25 m
    /// one is for whoever asks for a relief at least that coarse.
    fn fetch_mdt(
        &self,
        bbox: &BoundingBox,
        proj: &LocalProjection,
        target_resolution_m: f64,
    ) -> Result<FetchOutcome<ElevationGrid>> {
        let dataset = if target_resolution_m >= IgnMdtDataset::Mdt25.nominal_resolution_m() {
            IgnMdtDataset::Mdt25
        } else {
            IgnMdtDataset::Mdt05
        };
        self.wcs
            .fetch_elevation_cached(bbox, proj, dataset, IgnGridFormat::AsciiGrid)
    }
}

/// Europe provider for France: IGN France RGE ALTI (via Géoplateforme WMS-R) & BD ORTHO (WMTS),
/// configured from `providers/fr/ign.toml`.
pub struct IgnFranceProvider {
    manifest: ProviderManifest,
    elev_cap: CapabilitySpec,
    pub wms_r_base_url: String,
    pub wmts_base_url: String,
    transport: Arc<dyn HttpTransport>,
    cache: Option<ElevationDiskCache>,
    scheduler: Arc<HostScheduler>,
}

impl IgnFranceProvider {
    pub const GEOPF_WMS_R_URL: &'static str = "https://data.geopf.fr/wms-r";
    pub const GEOPF_WMTS_URL: &'static str = "https://data.geopf.fr/wmts";

    pub fn new() -> Self {
        Self::with_transport(Arc::new(CurlHttpTransport::default()))
    }

    pub fn with_transport(transport: Arc<dyn HttpTransport>) -> Self {
        Self::with_transport_and_cache(transport, None)
    }

    pub fn with_transport_and_cache(
        transport: Arc<dyn HttpTransport>,
        cache: Option<ElevationDiskCache>,
    ) -> Self {
        let manifest = builtin_manifest("france-ign").expect("built-in france-ign manifest");
        let elev_cap = manifest
            .capability(CapabilityKind::Elevation)
            .cloned()
            .expect("france-ign elevation capability");
        let wms_r_base_url = elev_cap.url.clone();
        let wmts_base_url = manifest
            .capability(CapabilityKind::Ortho)
            .map(|c| c.url.clone())
            .unwrap_or_else(|| Self::GEOPF_WMTS_URL.to_string());
        let scheduler = Arc::new(HostScheduler::new());
        scheduler.register_url_policy(&wms_r_base_url, HostPolicy::from_capability(&elev_cap));
        Self {
            manifest,
            elev_cap,
            wms_r_base_url,
            wmts_base_url,
            transport,
            cache,
            scheduler,
        }
    }

    pub fn with_scheduler(mut self, scheduler: Arc<HostScheduler>) -> Self {
        self.scheduler = scheduler;
        self
    }

    /// Builds a Géoplateforme WMS-R `GetMap` elevation URL for `RGE ALTI` (`image/geotiff`).
    pub fn build_rge_alti_wmsr_url(&self, bbox: &BoundingBox, target_resolution_m: f64) -> String {
        let mut cap = self.elev_cap.clone();
        cap.url = self.wms_r_base_url.clone();
        DeclarativeElevationProvider::new(
            self.manifest.clone(),
            cap,
            Arc::clone(&self.transport),
            self.cache.clone(),
            Arc::clone(&self.scheduler),
        )
        .build_wms_elevation_url(bbox, target_resolution_m)
    }

    /// Builds a Géoplateforme BD ORTHO WMTS tile URL (`ORTHOIMAGERY.ORTHOPHOTOS`).
    pub fn build_bd_ortho_tile_url(&self, z: u8, x: u32, y: u32) -> String {
        format!(
            "{}?SERVICE=WMTS&REQUEST=GetTile&VERSION=1.0.0&LAYER=ORTHOIMAGERY.ORTHOPHOTOS&STYLE=normal&TILEMATRIXSET=PM&TILEMATRIX={}&TILEROW={}&TILECOL={}&FORMAT=image/jpeg",
            self.wmts_base_url, z, y, x
        )
    }
}

impl Default for IgnFranceProvider {
    fn default() -> Self {
        Self::new()
    }
}

impl GeoProvider for IgnFranceProvider {
    fn id(&self) -> &str {
        &self.manifest.id
    }

    fn name(&self) -> &str {
        &self.manifest.name
    }

    fn region_label(&self) -> &str {
        self.manifest.effective_region_label()
    }

    fn priority(&self) -> u8 {
        self.manifest.priority
    }

    fn supports_bbox(&self, bbox: &BoundingBox) -> bool {
        self.manifest.coverage.supports_bbox(bbox)
    }

    fn dem_resolution_m(&self) -> f64 {
        self.elev_cap.resolution_m
    }

    fn fetch_elevation(
        &self,
        bbox: &BoundingBox,
        proj: &LocalProjection,
        target_resolution_m: f64,
    ) -> Result<ElevationGrid> {
        self.fetch_elevation_cached(bbox, proj, target_resolution_m)
            .map(|o| o.data)
    }

    fn fetch_elevation_cached(
        &self,
        bbox: &BoundingBox,
        proj: &LocalProjection,
        target_resolution_m: f64,
    ) -> Result<FetchOutcome<ElevationGrid>> {
        if !self.supports_bbox(bbox) {
            return Err(GeoError::UnsupportedRegion(
                "bbox outside metropolitan France".into(),
            ));
        }
        let mut cap = self.elev_cap.clone();
        cap.url = self.wms_r_base_url.clone();
        DeclarativeElevationProvider::new(
            self.manifest.clone(),
            cap,
            Arc::clone(&self.transport),
            self.cache.clone(),
            Arc::clone(&self.scheduler),
        )
        .fetch_elevation_cached(bbox, proj, target_resolution_m)
    }
}

/// Europe provider for Switzerland: Swisstopo `swissALTI3D` & `SWISSIMAGE`, configured from
/// `providers/ch/swisstopo.toml`.
pub struct SwisstopoProvider {
    manifest: ProviderManifest,
    elev_cap: CapabilitySpec,
    pub wms_base_url: String,
    pub stac_base_url: String,
    transport: Arc<dyn HttpTransport>,
    cache: Option<ElevationDiskCache>,
    scheduler: Arc<HostScheduler>,
}

impl SwisstopoProvider {
    pub const SWISSTOPO_WMS_URL: &'static str = "https://wms.geo.admin.ch/";
    pub const SWISSTOPO_STAC_URL: &'static str =
        "https://data.geo.admin.ch/api/stac/v0.9/collections/ch.swisstopo.swissalti3d";

    pub fn new() -> Self {
        Self::with_transport(Arc::new(CurlHttpTransport::default()))
    }

    pub fn with_transport(transport: Arc<dyn HttpTransport>) -> Self {
        Self::with_transport_and_cache(transport, None)
    }

    pub fn with_transport_and_cache(
        transport: Arc<dyn HttpTransport>,
        cache: Option<ElevationDiskCache>,
    ) -> Self {
        let manifest = builtin_manifest("ch-swisstopo").expect("built-in ch-swisstopo manifest");
        let elev_cap = manifest
            .capability(CapabilityKind::Elevation)
            .cloned()
            .expect("ch-swisstopo elevation capability");
        let wms_base_url = manifest
            .capability(CapabilityKind::Ortho)
            .map(|c| c.url.clone())
            .unwrap_or_else(|| Self::SWISSTOPO_WMS_URL.to_string());
        let stac_base_url = elev_cap.url.clone();
        let scheduler = Arc::new(HostScheduler::new());
        scheduler.register_url_policy(&stac_base_url, HostPolicy::from_capability(&elev_cap));
        Self {
            manifest,
            elev_cap,
            wms_base_url,
            stac_base_url,
            transport,
            cache,
            scheduler,
        }
    }

    pub fn with_scheduler(mut self, scheduler: Arc<HostScheduler>) -> Self {
        self.scheduler = scheduler;
        self
    }

    /// Builds a Swisstopo WMS `GetMap` URL for `SWISSIMAGE` orthophotos.
    pub fn build_swissimage_wms_url(&self, bbox: &BoundingBox, width: u32, height: u32) -> String {
        let layer = self
            .manifest
            .capability(CapabilityKind::Ortho)
            .and_then(|c| c.layer.as_deref())
            .unwrap_or("ch.swisstopo.swissimage-product");
        format!(
            "{}?SERVICE=WMS&VERSION=1.3.0&REQUEST=GetMap&LAYERS={}&CRS=EPSG:4326&BBOX={:.6},{:.6},{:.6},{:.6}&WIDTH={}&HEIGHT={}&FORMAT=image/jpeg",
            self.wms_base_url, layer, bbox.min_lat, bbox.min_lon, bbox.max_lat, bbox.max_lon, width, height
        )
    }

    /// Builds a Swisstopo STAC item query URL for `swissALTI3D` elevation GeoTIFFs.
    pub fn build_swissalti3d_stac_url(&self, bbox: &BoundingBox) -> String {
        format!(
            "{}/items?bbox={:.6},{:.6},{:.6},{:.6}",
            self.stac_base_url, bbox.min_lon, bbox.min_lat, bbox.max_lon, bbox.max_lat
        )
    }
}

impl Default for SwisstopoProvider {
    fn default() -> Self {
        Self::new()
    }
}

impl GeoProvider for SwisstopoProvider {
    fn id(&self) -> &str {
        &self.manifest.id
    }

    fn name(&self) -> &str {
        &self.manifest.name
    }

    fn region_label(&self) -> &str {
        self.manifest.effective_region_label()
    }

    fn priority(&self) -> u8 {
        self.manifest.priority
    }

    fn supports_bbox(&self, bbox: &BoundingBox) -> bool {
        self.manifest.coverage.supports_bbox(bbox)
    }

    fn dem_resolution_m(&self) -> f64 {
        self.elev_cap.resolution_m
    }

    fn fetch_elevation(
        &self,
        bbox: &BoundingBox,
        proj: &LocalProjection,
        target_resolution_m: f64,
    ) -> Result<ElevationGrid> {
        self.fetch_elevation_cached(bbox, proj, target_resolution_m)
            .map(|o| o.data)
    }

    fn fetch_elevation_cached(
        &self,
        bbox: &BoundingBox,
        proj: &LocalProjection,
        target_resolution_m: f64,
    ) -> Result<FetchOutcome<ElevationGrid>> {
        if !self.supports_bbox(bbox) {
            return Err(GeoError::UnsupportedRegion(
                "bbox outside Switzerland".into(),
            ));
        }
        let mut cap = self.elev_cap.clone();
        cap.url = self.stac_base_url.clone();
        DeclarativeElevationProvider::new(
            self.manifest.clone(),
            cap,
            Arc::clone(&self.transport),
            self.cache.clone(),
            Arc::clone(&self.scheduler),
        )
        .fetch_elevation_cached(bbox, proj, target_resolution_m)
    }
}

/// Global fallback provider wielding AWS Terrain Tiles (Mapzen Terrarium PNG tiles).
pub struct GlobalFallbackProvider {
    pub terrarium_base_url: String,
    pub copernicus_base_url: String,
    pub worldcover_base_url: String,
    pub canopy_base_url: String,
    transport: Arc<dyn HttpTransport>,
    cache: Option<ElevationDiskCache>,
}

impl GlobalFallbackProvider {
    pub const AWS_TERRARIUM_URL: &'static str =
        "https://s3.amazonaws.com/elevation-tiles-prod/terrarium";
    pub const COPERNICUS_GLO30_URL: &'static str =
        "https://copernicus-dem-30m.s3.amazonaws.com";
    pub const ESA_WORLDCOVER_URL: &'static str =
        "https://esa-worldcover.s3.eu-central-1.amazonaws.com/v200/2021/map";
    pub const META_CANOPY_URL: &'static str =
        "https://dataforgood-fb-data.s3.amazonaws.com/forests/v1/alsgedi_global_v6_float";

    pub fn new() -> Self {
        Self::with_transport_and_cache(
            Arc::new(CurlHttpTransport::default()),
            Some(ElevationDiskCache::default()),
        )
    }

    pub fn with_transport(transport: Arc<dyn HttpTransport>) -> Self {
        Self::with_transport_and_cache(transport, None)
    }

    pub fn with_transport_and_cache(
        transport: Arc<dyn HttpTransport>,
        cache: Option<ElevationDiskCache>,
    ) -> Self {
        Self {
            terrarium_base_url: Self::AWS_TERRARIUM_URL.to_string(),
            copernicus_base_url: Self::COPERNICUS_GLO30_URL.to_string(),
            worldcover_base_url: Self::ESA_WORLDCOVER_URL.to_string(),
            canopy_base_url: Self::META_CANOPY_URL.to_string(),
            transport,
            cache,
        }
    }

    /// Computes Slippy-Map tile indices `(x, y)` at `zoom` for `(lat, lon)`.
    pub fn lat_lon_to_tile(lat: f64, lon: f64, zoom: u8) -> (u32, u32) {
        let n = (1_u64 << zoom) as f64;
        let x = ((lon + 180.0) / 360.0 * n).floor().clamp(0.0, n - 1.0) as u32;
        let lat_rad = lat.clamp(-85.0511, 85.0511).to_radians();
        let y = ((1.0 - (lat_rad.tan() + 1.0 / lat_rad.cos()).ln() / std::f64::consts::PI) / 2.0
            * n)
            .floor()
            .clamp(0.0, n - 1.0) as u32;
        (x, y)
    }

    /// Returns geographic bounds `(min_lat, min_lon, max_lat, max_lon)` of a WebMercator tile `(z, x, y)`.
    pub fn tile_bounds(z: u8, x: u32, y: u32) -> BoundingBox {
        let n = (1_u64 << z) as f64;
        let min_lon = x as f64 / n * 360.0 - 180.0;
        let max_lon = (x + 1) as f64 / n * 360.0 - 180.0;
        let tile_y_to_lat = |ty: f64| -> f64 {
            let merc = std::f64::consts::PI * (1.0 - 2.0 * ty / n);
            merc.sinh().atan().to_degrees()
        };
        let max_lat = tile_y_to_lat(y as f64);
        let min_lat = tile_y_to_lat((y + 1) as f64);
        BoundingBox {
            min_lat,
            min_lon,
            max_lat,
            max_lon,
        }
    }

    /// Builds an AWS Terrain Tiles Terrarium PNG URL `{base}/{z}/{x}/{y}.png`.
    pub fn build_terrarium_tile_url(&self, z: u8, x: u32, y: u32) -> String {
        format!("{}/{}/{}/{}.png", self.terrarium_base_url, z, x, y)
    }

    /// Builds the Copernicus DEM GLO-30 GeoTIFF URL for the 1°×1° tile containing `(lat, lon)`.
    pub fn build_copernicus_glo30_tile_url(&self, lat: f64, lon: f64) -> String {
        let lat_floor = lat.floor() as i32;
        let lon_floor = lon.floor() as i32;
        let ns = if lat_floor >= 0 { 'N' } else { 'S' };
        let ew = if lon_floor >= 0 { 'E' } else { 'W' };
        let tile_name = format!(
            "Copernicus_DSM_COG_10_{}{:02}_00_{}{:03}_00_DEM",
            ns,
            lat_floor.abs(),
            ew,
            lon_floor.abs()
        );
        format!("{}/{tile_name}/{tile_name}.tif", self.copernicus_base_url)
    }

    /// Builds the ESA WorldCover 10m v200 COG URL for the 3°×3° tile containing `(lat, lon)`.
    pub fn build_worldcover_tile_url(&self, lat: f64, lon: f64) -> String {
        let lat_snap = (lat / 3.0).floor() as i32 * 3;
        let lon_snap = (lon / 3.0).floor() as i32 * 3;
        let ns = if lat_snap >= 0 { 'N' } else { 'S' };
        let ew = if lon_snap >= 0 { 'E' } else { 'W' };
        format!(
            "{}/ESA_WorldCover_10m_2021_v200_{}{:02}{}{:03}_Map.tif",
            self.worldcover_base_url,
            ns,
            lat_snap.abs(),
            ew,
            lon_snap.abs()
        )
    }

    /// Maps an ESA WorldCover 10m raster class ID to [`LandCoverKind`].
    pub fn map_worldcover_class(class_id: u8) -> Option<LandCoverKind> {
        match class_id {
            10 | 20 | 95 => Some(LandCoverKind::Forest), // Tree cover, Shrubland, Mangroves
            30 | 40 | 90 => Some(LandCoverKind::Grass),  // Grassland, Cropland, Herbaceous wetland
            50 => Some(LandCoverKind::Urban),            // Built-up
            60 => Some(LandCoverKind::Rock),             // Bare / sparse vegetation
            80 => Some(LandCoverKind::Water),            // Permanent water bodies
            _ => None,
        }
    }

    /// Decodes a Mapzen/AWS Terrarium PNG (`elevation = (R * 256 + G + B / 256) - 32768`) into meters.
    pub fn decode_terrarium_png(bytes: &[u8]) -> Result<(u32, u32, Vec<f32>)> {
        let decoder = png::Decoder::new(Cursor::new(bytes));
        let mut reader = decoder
            .read_info()
            .map_err(|e| GeoError::ParseError(format!("invalid Terrarium PNG header: {e}")))?;
        let mut buf = vec![0; reader.output_buffer_size().unwrap_or(0)];
        let info = reader
            .next_frame(&mut buf)
            .map_err(|e| GeoError::ParseError(format!("invalid Terrarium PNG frame: {e}")))?;
        let raw = &buf[..info.buffer_size()];
        let channels = match info.color_type {
            png::ColorType::Rgb => 3,
            png::ColorType::Rgba => 4,
            other => {
                return Err(GeoError::ParseError(format!(
                    "unsupported Terrarium PNG color type {other:?}"
                )));
            }
        };

        let mut elevations = Vec::with_capacity((info.width * info.height) as usize);
        for px in raw.chunks_exact(channels) {
            let r = px[0] as f32;
            let g = px[1] as f32;
            let b = px[2] as f32;
            elevations.push((r * 256.0 + g + b / 256.0) - 32768.0);
        }
        Ok((info.width, info.height, elevations))
    }
}

impl Default for GlobalFallbackProvider {
    fn default() -> Self {
        Self::new()
    }
}

impl GeoProvider for GlobalFallbackProvider {
    fn id(&self) -> &str {
        "global-fallback"
    }

    fn name(&self) -> &str {
        "Global Fallback (AWS Terrain Tiles / Mapzen Terrarium)"
    }

    fn region_label(&self) -> &str {
        "Global"
    }

    fn priority(&self) -> u8 {
        10
    }

    fn supports_bbox(&self, bbox: &BoundingBox) -> bool {
        bbox.min_lat >= -85.0 && bbox.max_lat <= 85.0
    }

    fn dem_resolution_m(&self) -> f64 {
        30.0
    }

    fn fetch_elevation(
        &self,
        bbox: &BoundingBox,
        proj: &LocalProjection,
        target_resolution_m: f64,
    ) -> Result<ElevationGrid> {
        self.fetch_elevation_cached(bbox, proj, target_resolution_m)
            .map(|o| o.data)
    }

    /// Every relief tile the box needs, stitched into one grid.
    ///
    /// One tile of `z12` covers about 6,5 km of ground: a stage box is two tiles wide and two
    /// tall, and a box of four by four tiles (13 km) is still `z12`. Asking only for the tile
    /// under the centre of the box — what this provider used to do — leaves most of the box with
    /// no relief at all, and a sampler clamping at the border of the tile invents a ground that
    /// has nothing to do with the place: a road beyond the border copies one row of the tile and
    /// climbs and falls with it. A box bigger than [`TERRARIUM_MAX_TILES`] drops one zoom level at
    /// a time instead of being covered by a postage stamp of terrain.
    fn fetch_elevation_cached(
        &self,
        bbox: &BoundingBox,
        proj: &LocalProjection,
        _target_resolution_m: f64,
    ) -> Result<FetchOutcome<ElevationGrid>> {
        let (zoom, (x0, x1), (y0, y1)) = Self::tile_range(bbox);
        let mut rasters = Vec::with_capacity(((x1 - x0 + 1) * (y1 - y0 + 1)) as usize);
        let mut tally = TileTally {
            total: (x1 - x0 + 1) * (y1 - y0 + 1),
            ..TileTally::default()
        };
        let mut from_network = false;
        let mut last_url = String::new();
        for ty in y0..=y1 {
            for tx in x0..=x1 {
                let (raster, cached, url) = self.tile_raster(zoom, tx, ty, bbox)?;
                tally.cached += u32::from(cached);
                from_network |= !cached;
                last_url = url;
                rasters.push(raster);
            }
        }
        // The tiles are georeferenced in degrees and the frame is in local metres, and the
        // projection turns one into the other with a scale that changes with latitude and a
        // rotation of a few milliradians: laid out one by one, neighbouring tiles end up metres
        // apart at the far end of their edge, which on a cliff is tens of metres of height. The
        // stitch unprojects every node and reads it from the tile it really stands on.
        let (data, seam_max_m) = match stitch_mdt_tiles(&rasters, proj, bbox, TERRARIUM_SEAM_TOLERANCE_M)
        {
            Ok(stitched) => stitched,
            // Two neighbouring tiles of the global relief that disagree are still the relief we
            // have: the seam is left as it is instead of leaving the stage without ground.
            Err(_) => stitch_mdt_tiles(&rasters, proj, bbox, f64::INFINITY)?,
        };
        tally.seam_max_m = seam_max_m;
        Ok(FetchOutcome {
            data,
            cache_hit: !from_network,
            source: if from_network {
                last_url
            } else {
                format!("disk-cache · {} teselas", tally.total)
            },
            tiles: Some(tally),
        })
    }
}

/// Zoom of the relief tiles: `z12`, about 26 m per cell at the latitude of the Alps.
const TERRARIUM_ZOOM: u8 = 12;
/// Zooms a box falls back to, in order, when it needs more than [`TERRARIUM_MAX_TILES`] tiles.
const TERRARIUM_LOWER_ZOOMS: [u8; 2] = [11, 10];
/// Tiles one box may ask for. Six by six tiles of `z12` is a box of about 40 km across, which
/// covers a stage and a small open world at the finest relief there is; past that the box is
/// served one zoom level coarser instead of as a mosaic of hundreds of tiles, and the journal says
/// which zoom answered.
const TERRARIUM_MAX_TILES: usize = 36;
/// How far two neighbouring tiles may disagree on the cells they share, in metres.
const TERRARIUM_SEAM_TOLERANCE_M: f64 = 2.0;

impl GlobalFallbackProvider {
    /// Zoom and tile range a box is served with: the finest zoom that covers it with at most
    /// [`TERRARIUM_MAX_TILES`] tiles.
    fn tile_range(bbox: &BoundingBox) -> (u8, (u32, u32), (u32, u32)) {
        let range = |zoom: u8| {
            let (x0, _) = Self::lat_lon_to_tile(bbox.min_lat, bbox.min_lon, zoom);
            let (x1, _) = Self::lat_lon_to_tile(bbox.max_lat, bbox.max_lon, zoom);
            let (_, y0) = Self::lat_lon_to_tile(bbox.max_lat, bbox.min_lon, zoom);
            let (_, y1) = Self::lat_lon_to_tile(bbox.min_lat, bbox.max_lon, zoom);
            ((x0.min(x1), x0.max(x1)), (y0.min(y1), y0.max(y1)))
        };
        let mut zoom = TERRARIUM_ZOOM;
        let mut range_now = range(zoom);
        for lower in TERRARIUM_LOWER_ZOOMS {
            let count = (range_now.0.1 - range_now.0.0 + 1) as usize
                * (range_now.1.1 - range_now.1.0 + 1) as usize;
            if count <= TERRARIUM_MAX_TILES {
                break;
            }
            zoom = lower;
            range_now = range(zoom);
        }
        (zoom, range_now.0, range_now.1)
    }

    /// One relief tile: its disk cache entry when it has one, the network otherwise. The third
    /// value is the URL it came from, for the journal, and it is empty off the cache.
    fn tile_raster(
        &self,
        zoom: u8,
        tx: u32,
        ty: u32,
        bbox: &BoundingBox,
    ) -> Result<(GeoRaster, bool, String)> {
        let tile_key = format!("global_terrarium_pc_z{zoom}_{tx}_{ty}");
        let cache_key = ElevationDiskCache::cache_key("global", &tile_key, bbox);
        if let Some(cache) = &self.cache {
            if let Some(raster) = cache.get_raster(&cache_key) {
                return Ok((raster, true, String::new()));
            }
        }
        let url = self.build_terrarium_tile_url(zoom, tx, ty);
        let resp = self.transport.get(&url)?;
        if !(200..300).contains(&resp.status) {
            return Err(GeoError::HttpError {
                status: Some(resp.status),
                url,
                message: String::from_utf8_lossy(&resp.body).into_owned(),
            });
        }
        let (w, h, elevations) = Self::decode_terrarium_png(&resp.body)?;
        let tile_bbox = Self::tile_bounds(zoom, tx, ty);
        // A tile's 256 samples are the *centres* of its cells, not the corners of its box: the first
        // one sits half a cell inside the north-west corner and the last half a cell inside the
        // south-east one, and its neighbour starts where the next cell centre is. Read as corners,
        // every tile lands half a cell (thirteen metres on `z12`) off its own ground, and the edge it
        // shares with its neighbour comes out tens of metres of height apart on a slope. The
        // georeferencing below is the one `GeoRaster` uses for a pixel-centred grid: the first node
        // half a cell inside the tiepoint.
        let d_lon = (tile_bbox.max_lon - tile_bbox.min_lon) / w.max(1) as f64;
        let d_lat = (tile_bbox.max_lat - tile_bbox.min_lat) / h.max(1) as f64;
        let raster = GeoRaster::new(
            tile_bbox.min_lon + 0.5 * d_lon,
            tile_bbox.max_lat - 0.5 * d_lat,
            d_lon,
            d_lat,
            w as usize,
            h as usize,
            elevations,
            None,
        )?;
        if let Some(cache) = &self.cache {
            let _ = cache.put_raster(&cache_key, &raster);
        }
        Ok((raster, false, url))
    }
}

/// Registry selecting the highest-priority geospatial providers for any bounding box.
pub struct GeoProviderRegistry {
    providers: Vec<Arc<dyn GeoProvider>>,
}

impl GeoProviderRegistry {
    pub fn empty() -> Self {
        Self {
            providers: Vec::new(),
        }
    }

    /// Creates a registry pre-populated from the built-in declarative TOML catalog
    /// (Spain IGN, Swisstopo, PDOK NL, IGN France, and Global Fallback).
    pub fn with_defaults(transport: Arc<dyn HttpTransport>) -> Self {
        ProviderCatalog::builtin()
            .map(|cat| cat.elevation_registry(transport.clone(), None))
            .unwrap_or_else(|_| {
                let mut reg = Self::empty();
                reg.register(Arc::new(SpainIgnProvider::with_transport(transport.clone())));
                reg.register(Arc::new(IgnFranceProvider::with_transport(transport.clone())));
                reg.register(Arc::new(SwisstopoProvider::with_transport(transport.clone())));
                reg.register(Arc::new(GlobalFallbackProvider::with_transport(transport)));
                reg
            })
    }

    /// Creates a registry with persistent disk caching enabled for supported providers.
    pub fn with_cached_defaults(
        transport: Arc<dyn HttpTransport>,
        cache: ElevationDiskCache,
    ) -> Self {
        ProviderCatalog::builtin()
            .map(|cat| cat.elevation_registry(transport.clone(), Some(cache.clone())))
            .unwrap_or_else(|_| {
                let mut reg = Self::empty();
                reg.register(Arc::new(SpainIgnProvider::with_transport_and_cache(
                    transport.clone(),
                    Some(cache.clone()),
                )));
                reg.register(Arc::new(IgnFranceProvider::with_transport(transport.clone())));
                reg.register(Arc::new(SwisstopoProvider::with_transport(transport.clone())));
                reg.register(Arc::new(GlobalFallbackProvider::with_transport_and_cache(
                    transport,
                    Some(cache),
                )));
                reg
            })
    }

    pub fn register(&mut self, provider: Arc<dyn GeoProvider>) {
        self.providers.push(provider);
        self.providers
            .sort_by_key(|p| std::cmp::Reverse(p.priority()));
    }

    /// Returns all providers supporting `bbox`, ordered from highest priority to lowest.
    pub fn providers_for_bbox(&self, bbox: &BoundingBox) -> Vec<Arc<dyn GeoProvider>> {
        self.providers
            .iter()
            .filter(|p| p.supports_bbox(bbox))
            .cloned()
            .collect()
    }

    /// Returns the single highest-priority provider supporting `bbox`.
    pub fn best_provider_for_bbox(&self, bbox: &BoundingBox) -> Option<Arc<dyn GeoProvider>> {
        self.providers.iter().find(|p| p.supports_bbox(bbox)).cloned()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::providers::http::MockHttpTransport;

    #[test]
    fn provider_registry_selects_spain_france_swiss_and_global() {
        let mock = Arc::new(MockHttpTransport::new());
        let reg = GeoProviderRegistry::with_defaults(mock);

        let madrid = BoundingBox::new(40.40, -3.72, 40.43, -3.68).unwrap();
        assert_eq!(reg.best_provider_for_bbox(&madrid).unwrap().id(), "spain-ign");

        let paris = BoundingBox::new(48.84, 2.32, 48.87, 2.36).unwrap();
        assert_eq!(reg.best_provider_for_bbox(&paris).unwrap().id(), "france-ign");

        let zurich = BoundingBox::new(47.36, 8.52, 47.39, 8.56).unwrap();
        assert_eq!(reg.best_provider_for_bbox(&zurich).unwrap().id(), "ch-swisstopo");

        let japan = BoundingBox::new(35.34, 138.70, 35.38, 138.75).unwrap();
        assert_eq!(
            reg.best_provider_for_bbox(&japan).unwrap().id(),
            "global-fallback"
        );
    }

    #[test]
    fn global_terrarium_png_decoding_and_tile_urls() {
        // A Terrarium PNG whose north-west corner carries the four heights of the formula.
        let png_bytes = terrarium_png(16, |col, row| match (col, row) {
            (0, 0) => 100.0,
            (1, 0) => 256.5,
            (0, 1) => 0.0,
            (1, 1) => -12.0,
            _ => 100.0,
        });
        let (w, h, elevations) = GlobalFallbackProvider::decode_terrarium_png(&png_bytes).unwrap();
        assert_eq!((w, h), (16, 16));
        assert!((elevations[0] - 100.0).abs() < 0.01);
        assert!((elevations[1] - 256.5).abs() < 0.01);
        assert!((elevations[16] - 0.0).abs() < 0.01);
        assert!((elevations[17] - (-12.0)).abs() < 0.01);

        let mock = Arc::new(MockHttpTransport::new());
        mock.push_response(GlobalFallbackProvider::AWS_TERRARIUM_URL, 200, png_bytes);
        let provider = GlobalFallbackProvider::with_transport(mock);

        let proj = LocalProjection::new(35.36, 138.725).unwrap();
        let fuji = BoundingBox::new(35.35, 138.71, 35.37, 138.74).unwrap();
        let outcome = provider.fetch_elevation_cached(&fuji, &proj, 30.0).unwrap();
        assert_eq!(outcome.tiles.expect("teselas").total, 1);
        let [x0, z0, x1, z1] = outcome.data.bounds_local();
        assert!(x0 < 0.0 && x1 > 0.0 && z0 < 0.0 && z1 > 0.0, "cubre la caja");

        let cop_url = provider.build_copernicus_glo30_tile_url(35.36, 138.72);
        assert!(cop_url.contains("Copernicus_DSM_COG_10_N35_00_E138_00_DEM"));
        let wc_url = provider.build_worldcover_tile_url(40.4, -3.7);
        assert!(wc_url.contains("ESA_WorldCover_10m_2021_v200_N39W006_Map.tif"));
        assert_eq!(
            GlobalFallbackProvider::map_worldcover_class(10),
            Some(LandCoverKind::Forest)
        );
    }

    /// A relief PNG of `side` pixels whose height depends on the pixel, so a mosaic can be told
    /// apart from one tile repeated.
    fn terrarium_png(side: u32, height: impl Fn(u32, u32) -> f32) -> Vec<u8> {
        let mut rgb = Vec::new();
        for row in 0..side {
            for col in 0..side {
                let v = height(col, row) + 32768.0;
                let r = (v / 256.0).floor() as u8;
                let rem = v - f32::from(r) * 256.0;
                let g = rem.floor() as u8;
                let b = ((rem - f32::from(g)) * 256.0).round().clamp(0.0, 255.0) as u8;
                rgb.extend_from_slice(&[r, g, b]);
            }
        }
        let mut png_bytes = Vec::new();
        {
            let mut enc = png::Encoder::new(&mut png_bytes, side, side);
            enc.set_color(png::ColorType::Rgb);
            enc.set_depth(png::BitDepth::Eight);
            let mut writer = enc.write_header().unwrap();
            writer.write_image_data(&rgb).unwrap();
        }
        png_bytes
    }

    #[test]
    fn a_stage_box_is_covered_by_every_relief_tile_it_needs() {
        // A box of 9 km by 7 km needs two tiles each way at this latitude. Asking only for the
        // tile under its centre left three quarters of the stage with no relief: the sampler
        // clamps at the border of the one tile it got and copies one row of it, which is what put
        // a hundred-metre climb in the middle of the road profile.
        let side = 16;
        let mock = Arc::new(MockHttpTransport::new());
        mock.push_response(
            GlobalFallbackProvider::AWS_TERRARIUM_URL,
            200,
            terrarium_png(side, |col, _row| 400.0 + col as f32),
        );
        let provider = GlobalFallbackProvider::with_transport(mock.clone());
        let bbox = BoundingBox::new(47.5976, 13.0291, 47.6789, 13.1210).unwrap();
        let proj = LocalProjection::new(47.63825, 13.07505).unwrap();
        let outcome = provider.fetch_elevation_cached(&bbox, &proj, 5.0).unwrap();
        let tally = outcome.tiles.expect("the journal says how many tiles came");
        assert_eq!(tally.total, 4, "dos teselas por lado");
        assert_eq!(mock.recorded_urls().len(), 4);
        // The stitched grid is cut to the box, so its cells are the tile's, not the box's: what
        // matters is that it reaches every corner of the box and not only the centre tile.
        let [x0, z0, x1, z1] = outcome.data.bounds_local();
        let [min_x, min_z] = proj.project(bbox.max_lat, bbox.min_lon);
        let [max_x, max_z] = proj.project(bbox.min_lat, bbox.max_lon);
        let slack_x = 0.1 * (max_x - min_x);
        let slack_z = 0.1 * (max_z - min_z);
        assert!(
            (x0 - min_x).abs() <= slack_x && (max_x - x1).abs() <= slack_x,
            "la rejilla cosida no llega de esquina a esquina en x: {x0:.0}..{x1:.0} de {min_x:.0}..{max_x:.0}"
        );
        assert!(
            (z0 - min_z).abs() <= slack_z && (max_z - z1).abs() <= slack_z,
            "la rejilla cosida no llega de esquina a esquina en z: {z0:.0}..{z1:.0} de {min_z:.0}..{max_z:.0}"
        );
        let (lat, lon) = (bbox.center().0, bbox.center().1);
        let [cx, cz] = proj.project(lat, lon);
        assert!(outcome.data.sample(cx, cz).is_finite());
        // A corner of the box, which the tile under the centre never reached.
        let [ex, ez] = proj.project(bbox.min_lat + 0.002, bbox.min_lon + 0.002);
        assert!(outcome.data.sample(ex, ez).is_finite());
    }

    #[test]
    fn a_box_of_many_tiles_drops_a_zoom_instead_of_a_postage_stamp_of_relief() {
        let big = BoundingBox::new(45.0, 5.0, 46.0, 7.0).unwrap();
        let (zoom, (x0, x1), (y0, y1)) = GlobalFallbackProvider::tile_range(&big);
        assert!(zoom < TERRARIUM_ZOOM, "zoom {zoom}");
        assert!(((x1 - x0 + 1) * (y1 - y0 + 1)) as usize <= TERRARIUM_MAX_TILES);
        let stage = BoundingBox::new(47.5976, 13.0291, 47.6789, 13.1210).unwrap();
        let (stage_zoom, (sx0, sx1), (sy0, sy1)) = GlobalFallbackProvider::tile_range(&stage);
        assert_eq!(stage_zoom, TERRARIUM_ZOOM);
        assert_eq!(((sx1 - sx0 + 1) * (sy1 - sy0 + 1)) as usize, 4);
    }

    #[test]
    fn a_cached_global_grid_does_not_hide_the_ign_on_the_next_run() {
        let tmp = tempfile::tempdir().unwrap();
        let cache = ElevationDiskCache::new(tmp.path(), None);
        // Inside one lattice tile (-5.65..-5.60, 40.15..40.20): the IGN needs a single request.
        let bbox = BoundingBox::new(40.16, -5.63, 40.18, -5.61).unwrap();
        let proj = LocalProjection::new(40.17, -5.62).unwrap();

        // An earlier run fell back to the global grid, and that grid is on disk now.
        let mut rgb = Vec::new();
        for elev_m in [100.0_f32, 256.5, 0.0, -12.0] {
            let v = elev_m + 32768.0;
            let r = (v / 256.0).floor() as u8;
            let rem = v - f32::from(r) * 256.0;
            let g = rem.floor() as u8;
            let b = ((rem - f32::from(g)) * 256.0).round().clamp(0.0, 255.0) as u8;
            rgb.extend_from_slice(&[r, g, b]);
        }
        let mut png_bytes = Vec::new();
        {
            let mut enc = png::Encoder::new(&mut png_bytes, 2, 2);
            enc.set_color(png::ColorType::Rgb);
            enc.set_depth(png::BitDepth::Eight);
            let mut writer = enc.write_header().unwrap();
            writer.write_image_data(&rgb).unwrap();
        }
        let global_mock = Arc::new(MockHttpTransport::new());
        global_mock.push_response(
            GlobalFallbackProvider::AWS_TERRARIUM_URL,
            200,
            terrarium_png(16, |col, _row| 400.0 + col as f32),
        );
        GlobalFallbackProvider::with_transport_and_cache(global_mock, Some(cache.clone()))
            .fetch_elevation_cached(&bbox, &proj, 5.0)
            .unwrap();

        // This run the IGN answers. It must be asked first and its grid must be the one used.
        // The answer covers the tile's request: 0.06° each way, 0.02° cells.
        let ascii = "ncols 7\nnrows 7\nxllcenter -5.655\nyllcenter 40.145\ncellsize 0.02\nNODATA_value -9999\n500 500 500 500 500 500 500\n500 500 500 500 500 500 500\n500 500 500 500 500 500 500\n500 500 500 500 500 500 500\n500 500 500 500 500 500 500\n500 500 500 500 500 500 500\n500 500 500 500 500 500 500\n";
        let ign_mock = Arc::new(MockHttpTransport::new());
        ign_mock.push_response(
            crate::providers::spain::IGN_WCS_BASE_URL,
            200,
            ascii.as_bytes().to_vec(),
        );
        let registry = GeoProviderRegistry::with_cached_defaults(ign_mock.clone(), cache);
        let providers = registry.providers_for_bbox(&bbox);
        assert_eq!(providers[0].id(), "spain-ign");
        let outcome = providers[0].fetch_elevation_cached(&bbox, &proj, 5.0).unwrap();
        assert!(!outcome.cache_hit);
        assert_eq!(outcome.tiles.unwrap().total, 1);
        assert_eq!(ign_mock.recorded_urls().len(), 1);
        assert!((outcome.data.get(0, 0).unwrap() - 500.0).abs() < 1e-3);
    }
}
