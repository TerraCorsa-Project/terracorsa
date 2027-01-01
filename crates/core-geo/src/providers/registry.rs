// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 TerraCorsa Contributors

//! Capability-based provider traits (`OrthoProvider`, `VectorProvider`), declarative provider
//! adapters driven by TOML manifests, and unified `ProviderCatalog` / registries.

use std::collections::{BTreeMap, HashMap};
use std::sync::atomic::{AtomicUsize, Ordering};
use std::sync::{Arc, Mutex};
use std::time::Duration;

use serde::{Deserialize, Serialize};
use serde_json::Value;

use crate::error::{GeoError, OrthoFailure, OrthoFailureKind, Result};
use crate::proj::LocalProjection;
use crate::providers::cache::{
    detect_image_extension, DegradedRetryLedger, ElevationDiskCache, FetchOutcome, OrthoDiskCache,
};
use crate::providers::europe_global::{
    GeoProvider, GeoProviderRegistry, GlobalFallbackProvider, IgnFranceProvider, SpainIgnProvider,
    SwisstopoProvider,
};
use crate::providers::http::{HttpResponse, HttpTransport};
use crate::providers::manifest::{
    load_builtin_manifests, load_manifests_from_dir, CapabilityKind, CapabilitySpec, ProtocolKind,
    ProviderManifest,
};
use crate::providers::ortho::{decode_ortho_image, encode_png_rgb, ORTHO_FALLBACK_TILE_PX};
use crate::providers::ortho_grid::{
    ortho_grid_tiles_covering, OrthoGridImage, OrthoGridTile, ORTHO_GRID_TILE_PIXELS,
};
use crate::providers::cog::CogFile;
use crate::providers::osm::{Sleeper, ThreadSleeper};
use crate::providers::scheduler::{parse_retry_after, HostPolicy, HostScheduler};
use crate::providers::spain::{
    compose_ortho_photo, decode_geotiff, parse_elevation_payload, parse_mdt_tile, DecodedTiff,
    PnoaWmsClient, RasterCrs, PNOA_CACHE_TAG,
};
use crate::providers::tiled_relief::TiledRelief;
use crate::types::{BoundingBox, ElevationGrid};

/// Licence and attribution metadata carried by a declarative provider capability.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct CapabilityAttribution {
    pub provider_id: String,
    pub provider_name: String,
    pub kind_label: String,
    pub attribution: String,
    pub licence_id: String,
    pub licence_url: String,
    pub source_url: String,
    pub checked: String,
    pub redistributable: bool,
    pub commercial: bool,
    pub share_alike: bool,
}

impl CapabilityAttribution {
    pub fn from_manifest(manifest: &ProviderManifest, cap: &CapabilitySpec) -> Self {
        Self {
            provider_id: manifest.id.clone(),
            provider_name: manifest.name.clone(),
            kind_label: cap.kind.label().to_string(),
            attribution: cap.attribution.clone(),
            licence_id: cap.licence.id.clone(),
            licence_url: cap.licence.url.clone(),
            source_url: cap.url.clone(),
            checked: cap.checked.clone(),
            redistributable: cap.licence.redistributable,
            commercial: cap.licence.commercial,
            share_alike: cap.licence.share_alike,
        }
    }
}

/// Orthophoto tile provider capability trait.
pub trait OrthoProvider: Send + Sync {
    /// Stable machine identifier (matches manifest `id`).
    fn id(&self) -> &str;
    /// Human-readable provider name.
    fn name(&self) -> &str;
    /// Selection priority (higher wins when multiple providers cover a bounding box).
    fn priority(&self) -> u8;
    /// Returns `true` if this provider covers the given bounding box.
    fn supports_bbox(&self, bbox: &BoundingBox) -> bool;
    /// Nominal ground sampling distance in meters.
    fn resolution_m(&self) -> f64;
    /// Stable cache tag used inside `ortho_<tag>_g<level>_<x>_<y>_<pixels>`.
    fn cache_tag(&self) -> &str;
    /// Optional attribution metadata from the provider manifest.
    fn attribution(&self) -> Option<CapabilityAttribution> {
        None
    }
    /// Fetches a single global-grid orthophoto tile at `pixels × pixels` resolution.
    fn fetch_ortho_tile(&self, tile: OrthoGridTile, pixels: u32) -> Result<Vec<u8>>;
    /// Fetches and composes a batch of terrain-tile orthophoto requests.
    fn fetch_ortho_tiles_batch(
        &self,
        requests: &[OrthoPhotoRequestCompat],
        use_coarse_cache: bool,
    ) -> crate::providers::spain::OrthoPhotoBatch;
}

pub use crate::providers::spain::{
    OrthoGridFetch, OrthoPhotoBatch, OrthoPhotoRequest as OrthoPhotoRequestCompat, OrthoTilePhoto,
};

/// Generic vector data capability trait (interface for road/rail/POI/sign providers).
pub trait VectorProvider: Send + Sync {
    type Feature;
    fn id(&self) -> &str;
    fn supports_bbox(&self, bbox: &BoundingBox) -> bool;
    fn fetch_features(&self, bbox: &BoundingBox) -> Result<Vec<Self::Feature>>;
}

/// Registry selecting the highest-priority [`OrthoProvider`] for any bounding box.
pub struct OrthoProviderRegistry {
    providers: Vec<Arc<dyn OrthoProvider>>,
}

impl OrthoProviderRegistry {
    pub fn empty() -> Self {
        Self {
            providers: Vec::new(),
        }
    }

    pub fn with_defaults(transport: Arc<dyn HttpTransport>) -> Self {
        ProviderCatalog::builtin()
            .map(|cat| cat.ortho_registry(transport.clone(), None))
            .unwrap_or_else(|_| Self::empty())
    }

    pub fn with_cached_defaults(
        transport: Arc<dyn HttpTransport>,
        cache: OrthoDiskCache,
    ) -> Self {
        ProviderCatalog::builtin()
            .map(|cat| cat.ortho_registry(transport.clone(), Some(cache.clone())))
            .unwrap_or_else(|_| Self::empty())
    }

    pub fn register(&mut self, provider: Arc<dyn OrthoProvider>) {
        self.providers.push(provider);
        self.providers
            .sort_by_key(|p| std::cmp::Reverse(p.priority()));
    }

    pub fn providers_for_bbox(&self, bbox: &BoundingBox) -> Vec<Arc<dyn OrthoProvider>> {
        self.providers
            .iter()
            .filter(|p| p.supports_bbox(bbox))
            .cloned()
            .collect()
    }

    pub fn best_provider_for_bbox(&self, bbox: &BoundingBox) -> Option<Arc<dyn OrthoProvider>> {
        self.providers.iter().find(|p| p.supports_bbox(bbox)).cloned()
    }
}

/// Registry selecting the highest-priority [`VectorProvider`] for any bounding box.
pub struct VectorProviderRegistry<F> {
    providers: Vec<(u8, Arc<dyn VectorProvider<Feature = F>>)>,
}

impl<F> Default for VectorProviderRegistry<F> {
    fn default() -> Self {
        Self::empty()
    }
}

impl<F> VectorProviderRegistry<F> {
    pub fn empty() -> Self {
        Self {
            providers: Vec::new(),
        }
    }

    pub fn register(&mut self, priority: u8, provider: Arc<dyn VectorProvider<Feature = F>>) {
        self.providers.push((priority, provider));
        self.providers.sort_by_key(|(prio, _)| std::cmp::Reverse(*prio));
    }

    pub fn providers_for_bbox(
        &self,
        bbox: &BoundingBox,
    ) -> Vec<Arc<dyn VectorProvider<Feature = F>>> {
        self.providers
            .iter()
            .filter(|(_, p)| p.supports_bbox(bbox))
            .map(|(_, p)| Arc::clone(p))
            .collect()
    }

    pub fn best_provider_for_bbox(
        &self,
        bbox: &BoundingBox,
    ) -> Option<Arc<dyn VectorProvider<Feature = F>>> {
        self.providers
            .iter()
            .find(|(_, p)| p.supports_bbox(bbox))
            .map(|(_, p)| Arc::clone(p))
    }
}

/// Catalog of declarative [`ProviderManifest`]s sharing one [`HostScheduler`].
pub struct ProviderCatalog {
    manifests: Vec<ProviderManifest>,
    scheduler: Arc<HostScheduler>,
}

impl ProviderCatalog {
    /// Loads the embedded built-in provider manifests and initializes the shared host scheduler.
    pub fn builtin() -> Result<Self> {
        Self::builtin_with_sleeper(Arc::new(ThreadSleeper))
    }

    /// Loads the embedded built-in provider manifests using a custom [`Sleeper`] for the host
    /// scheduler (e.g. `NoopSleeper` in offline mode or unit tests).
    pub fn builtin_with_sleeper(sleeper: Arc<dyn Sleeper>) -> Result<Self> {
        let manifests = load_builtin_manifests()?;
        let scheduler = Arc::new(HostScheduler::with_sleeper(sleeper));
        scheduler.register_manifests(&manifests);
        Ok(Self {
            manifests,
            scheduler,
        })
    }

    /// Loads all `*.toml` provider manifests from `dir` and initializes the shared host scheduler.
    pub fn from_dir(dir: &std::path::Path) -> Result<Self> {
        let manifests = load_manifests_from_dir(dir)?;
        let scheduler = Arc::new(HostScheduler::from_manifests(&manifests));
        Ok(Self {
            manifests,
            scheduler,
        })
    }

    pub fn manifests(&self) -> &[ProviderManifest] {
        &self.manifests
    }

    pub fn scheduler(&self) -> &Arc<HostScheduler> {
        &self.scheduler
    }

    /// Looks up the manifest attribution metadata for `(provider_id, capability_kind)`.
    pub fn attribution_for(
        &self,
        provider_id: &str,
        kind: CapabilityKind,
    ) -> Option<CapabilityAttribution> {
        let manifest = self.manifests.iter().find(|m| m.id == provider_id)?;
        let cap = manifest.capability(kind)?;
        Some(CapabilityAttribution::from_manifest(manifest, cap))
    }

    /// Builds a [`GeoProviderRegistry`] populated from all manifests declaring `elevation`.
    pub fn elevation_registry(
        &self,
        transport: Arc<dyn HttpTransport>,
        cache: Option<ElevationDiskCache>,
    ) -> GeoProviderRegistry {
        self.elevation_registry_with_sleeper(transport, cache, None)
    }

    /// Builds a [`GeoProviderRegistry`] overriding what a relief tile does between attempts.
    /// `offline_sleeper` is for lookups whose transport cannot answer (offline generation): a
    /// sleeper that does not sleep and a single attempt, so a cache miss comes back at once
    /// instead of spending the retry delays waiting for a network that is not there.
    pub fn elevation_registry_with_sleeper(
        &self,
        transport: Arc<dyn HttpTransport>,
        cache: Option<ElevationDiskCache>,
        offline_sleeper: Option<Arc<dyn Sleeper>>,
    ) -> GeoProviderRegistry {
        let mut reg = GeoProviderRegistry::empty();
        for manifest in &self.manifests {
            let Some(cap) = manifest.capability(CapabilityKind::Elevation) else {
                continue;
            };
            let provider: Arc<dyn GeoProvider> = match manifest.id.as_str() {
                "spain-ign" => {
                    let mut provider = SpainIgnProvider::with_transport_and_cache(
                        Arc::clone(&transport),
                        cache.clone(),
                    )
                    .with_scheduler(Arc::clone(&self.scheduler));
                    if let Some(ref sleeper) = offline_sleeper {
                        provider = provider.with_retry_policy(Arc::clone(sleeper), 1);
                    }
                    Arc::new(provider)
                }
                "france-ign" => Arc::new(
                    IgnFranceProvider::with_transport_and_cache(
                        Arc::clone(&transport),
                        cache.clone(),
                    )
                    .with_scheduler(Arc::clone(&self.scheduler)),
                ),
                "ch-swisstopo" => Arc::new(
                    SwisstopoProvider::with_transport_and_cache(
                        Arc::clone(&transport),
                        cache.clone(),
                    )
                    .with_scheduler(Arc::clone(&self.scheduler)),
                ),
                "global-fallback" => Arc::new(GlobalFallbackProvider::with_transport_and_cache(
                    Arc::clone(&transport),
                    cache.clone(),
                )),
                _ => Arc::new(DeclarativeElevationProvider::new(
                    manifest.clone(),
                    cap.clone(),
                    Arc::clone(&transport),
                    cache.clone(),
                    Arc::clone(&self.scheduler),
                )),
            };
            reg.register(provider);
        }
        reg
    }

    /// Builds an [`OrthoProviderRegistry`] populated from all manifests declaring `ortho`.
    pub fn ortho_registry(
        &self,
        transport: Arc<dyn HttpTransport>,
        cache: Option<OrthoDiskCache>,
    ) -> OrthoProviderRegistry {
        self.ortho_registry_with_sleeper(transport, cache, None)
    }

    /// Builds an [`OrthoProviderRegistry`] overriding retry sleep strategy and offline attempts.
    pub fn ortho_registry_with_sleeper(
        &self,
        transport: Arc<dyn HttpTransport>,
        cache: Option<OrthoDiskCache>,
        offline_sleeper: Option<Arc<dyn Sleeper>>,
    ) -> OrthoProviderRegistry {
        self.ortho_registry_with_ledger(
            transport,
            cache,
            offline_sleeper,
            DegradedRetryLedger::new(),
        )
    }

    /// Same as [`Self::ortho_registry_with_sleeper`], sharing the ledger of the tiles whose blurred
    /// copy was already asked for again with the rest of the build, so a tile that keeps failing
    /// is asked for once per build and not once per pass over the grid.
    pub fn ortho_registry_with_ledger(
        &self,
        transport: Arc<dyn HttpTransport>,
        cache: Option<OrthoDiskCache>,
        offline_sleeper: Option<Arc<dyn Sleeper>>,
        ledger: DegradedRetryLedger,
    ) -> OrthoProviderRegistry {
        let mut reg = OrthoProviderRegistry::empty();
        // A build with a sleeper of its own is the offline one: it must serve the blurred copy on
        // disk instead of asking the network to improve it.
        let refresh_degraded = offline_sleeper.is_none();
        for manifest in &self.manifests {
            let Some(cap) = manifest.capability(CapabilityKind::Ortho) else {
                continue;
            };
            if manifest.id == "spain-ign" {
                let mut client = PnoaWmsClient::with_transport_and_cache(
                    cap.url.clone(),
                    Arc::clone(&transport),
                    cache.clone(),
                )
                .with_scheduler(Arc::clone(&self.scheduler))
                .with_degraded_refresh(refresh_degraded)
                .with_degraded_ledger(ledger.clone());
                if let Some(ref sleeper) = offline_sleeper {
                    client = client.with_sleeper(Arc::clone(sleeper)).with_ortho_attempts(1);
                } else if let Some(attempts) = cap.max_attempts {
                    client = client.with_ortho_attempts(attempts);
                }
                reg.register(Arc::new(SpainPnoaOrthoAdapter {
                    manifest: manifest.clone(),
                    cap: cap.clone(),
                    client,
                }));
            } else {
                let mut provider = DeclarativeOrthoProvider::new(
                    manifest.clone(),
                    cap.clone(),
                    Arc::clone(&transport),
                    cache.clone(),
                    Arc::clone(&self.scheduler),
                )
                .with_degraded_refresh(refresh_degraded)
                .with_degraded_ledger(ledger.clone());
                if let Some(ref sleeper) = offline_sleeper {
                    provider = provider.with_sleeper(Arc::clone(sleeper));
                }
                reg.register(Arc::new(provider));
            }
        }
        reg
    }
}

/// Adapter exposing [`PnoaWmsClient`] as an [`OrthoProvider`] without changing its cache keys.
struct SpainPnoaOrthoAdapter {
    manifest: ProviderManifest,
    cap: CapabilitySpec,
    client: PnoaWmsClient,
}

impl OrthoProvider for SpainPnoaOrthoAdapter {
    fn id(&self) -> &str {
        &self.manifest.id
    }

    fn name(&self) -> &str {
        &self.manifest.name
    }

    fn priority(&self) -> u8 {
        self.manifest.priority
    }

    fn supports_bbox(&self, bbox: &BoundingBox) -> bool {
        self.manifest.coverage.supports_bbox(bbox)
    }

    fn resolution_m(&self) -> f64 {
        self.cap.resolution_m
    }

    fn cache_tag(&self) -> &str {
        PNOA_CACHE_TAG
    }

    fn attribution(&self) -> Option<CapabilityAttribution> {
        Some(CapabilityAttribution::from_manifest(&self.manifest, &self.cap))
    }

    fn fetch_ortho_tile(&self, tile: OrthoGridTile, pixels: u32) -> Result<Vec<u8>> {
        let bbox = tile
            .bbox()
            .ok_or_else(|| GeoError::InvalidBbox("invalid ortho grid tile".into()))?;
        let side = pixels.max(1);
        let outcome = self.client.fetch_ortho_bbox_cached(bbox, side, side)?;
        Ok(outcome.data)
    }

    fn fetch_ortho_tiles_batch(
        &self,
        requests: &[OrthoPhotoRequestCompat],
        use_coarse_cache: bool,
    ) -> OrthoPhotoBatch {
        if use_coarse_cache {
            self.client.fetch_ortho_tiles_cached(requests)
        } else {
            let mut photos = Vec::with_capacity(requests.len());
            let mut grid = OrthoGridFetch::default();
            for req in requests {
                match self.client.fetch_ortho_tile_refresh(*req) {
                    Ok(photo) => {
                        grid.tiles = grid.tiles.saturating_add(photo.grid_tiles);
                        grid.cached = grid.cached.saturating_add(photo.grid_cached);
                        if photo.low_quality {
                            grid.low_quality = grid.low_quality.saturating_add(1);
                        }
                        if photo.grid_missing > 0 {
                            grid.failed = grid.failed.saturating_add(photo.grid_missing);
                        }
                        grid.retries = grid.retries.saturating_add(photo.retries);
                        photos.push(Ok(photo));
                    }
                    Err(e) => {
                        grid.failed = grid.failed.saturating_add(1);
                        photos.push(Err(e));
                    }
                }
            }
            OrthoPhotoBatch { photos, grid }
        }
    }
}

/// Declarative orthophoto provider supporting WMS, WMTS, and XYZ tile services.
pub struct DeclarativeOrthoProvider {
    manifest: ProviderManifest,
    cap: CapabilitySpec,
    transport: Arc<dyn HttpTransport>,
    cache: Option<OrthoDiskCache>,
    scheduler: Arc<HostScheduler>,
    sleeper: Arc<dyn Sleeper>,
    cache_tag: String,
    /// The network is there: a tile that is on disk only as its coarse copy is asked for again at
    /// the size the build wanted instead of being served blurred for the rest of the cache's life.
    refresh_degraded: bool,
    /// Tiles whose coarse copy was already asked for again in this build.
    degraded_retried: DegradedRetryLedger,
    /// Source tiles of a service coarser than the grid, each shared by many grid tiles.
    parents: Mutex<HashMap<String, Vec<u8>>>,
}

/// True for an image that is nothing but white or nothing but black, JPEG noise aside.
fn is_blank_image(bytes: &[u8]) -> bool {
    decode_ortho_image(bytes).is_ok_and(|(_, _, rgb)| {
        !rgb.is_empty() && (rgb.iter().all(|v| *v >= 253) || rgb.iter().all(|v| *v <= 2))
    })
}

/// What one global grid tile gave, from the cache or from the service.
struct GridTileOutcome {
    bytes: Option<Vec<u8>>,
    cached: bool,
    low_quality: bool,
    /// The tile was on disk only as its coarse copy and the full-size image arrived this time.
    improved: bool,
    retries: u32,
    failure: Option<OrthoFailure>,
}

impl DeclarativeOrthoProvider {
    pub fn new(
        manifest: ProviderManifest,
        cap: CapabilitySpec,
        transport: Arc<dyn HttpTransport>,
        cache: Option<OrthoDiskCache>,
        scheduler: Arc<HostScheduler>,
    ) -> Self {
        let cache_tag = cap.effective_cache_tag(&manifest.id);
        scheduler.register_url_policy(&cap.url, HostPolicy::from_capability(&cap));
        Self {
            manifest,
            cap,
            transport,
            cache,
            scheduler,
            sleeper: Arc::new(ThreadSleeper),
            cache_tag,
            refresh_degraded: true,
            degraded_retried: DegradedRetryLedger::new(),
            parents: Mutex::new(HashMap::new()),
        }
    }

    pub fn with_sleeper(mut self, sleeper: Arc<dyn Sleeper>) -> Self {
        self.sleeper = sleeper;
        self
    }

    /// Sets whether the network may be asked again for a tile that is on disk only as its coarse
    /// copy. Offline builds turn it off: they serve what the cache holds.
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

    fn max_attempts(&self) -> u32 {
        self.cap.max_attempts.unwrap_or(3).max(1)
    }

    fn concurrency(&self) -> usize {
        self.cap.concurrency.unwrap_or(2).max(1) as usize
    }

    fn compose_round(&self) -> usize {
        self.cap.compose_round.unwrap_or(12).max(1)
    }

    fn build_wms_url(&self, bbox: &BoundingBox, width: u32, height: u32) -> String {
        let layer = self.cap.layer.as_deref().unwrap_or("");
        let style = self.cap.style.as_deref().unwrap_or("");
        let format = self.cap.format.as_deref().unwrap_or("image/jpeg");
        let use_crs84 = self
            .cap
            .epsg
            .iter()
            .any(|e| matches!(e, crate::providers::manifest::EpsgCode::Named(s) if s == "CRS:84"));
        let (crs, bbox_param) = if use_crs84 {
            (
                "CRS:84",
                format!(
                    "{:.6},{:.6},{:.6},{:.6}",
                    bbox.min_lon, bbox.min_lat, bbox.max_lon, bbox.max_lat
                ),
            )
        } else {
            (
                "EPSG:4326",
                format!(
                    "{:.6},{:.6},{:.6},{:.6}",
                    bbox.min_lat, bbox.min_lon, bbox.max_lat, bbox.max_lon
                ),
            )
        };
        format!(
            "{}?SERVICE=WMS&VERSION=1.3.0&REQUEST=GetMap&LAYERS={}&STYLES={}&CRS={}&BBOX={}&WIDTH={}&HEIGHT={}&FORMAT={}",
            self.cap.url.trim_end_matches('?'),
            urlencoding::encode(layer),
            urlencoding::encode(style),
            crs,
            bbox_param,
            width.max(1),
            height.max(1),
            urlencoding::encode(format),
        )
    }

    fn build_wmts_url(&self, z: u8, x: u32, y: u32) -> String {
        let layer = self.cap.layer.as_deref().unwrap_or("");
        let style = self.cap.style.as_deref().unwrap_or("normal");
        let tms = self.cap.tile_matrix_set.as_deref().unwrap_or("PM");
        let format = self.cap.format.as_deref().unwrap_or("image/jpeg");
        let matrix = match self.cap.tile_matrix_prefix.as_deref() {
            Some(prefix) if !prefix.is_empty() => format!("{prefix}{z}"),
            _ => z.to_string(),
        };
        format!(
            "{}?SERVICE=WMTS&REQUEST=GetTile&VERSION=1.0.0&LAYER={}&STYLE={}&TILEMATRIXSET={}&TILEMATRIX={}&TILEROW={}&TILECOL={}&FORMAT={}",
            self.cap.url.trim_end_matches('?'),
            urlencoding::encode(layer),
            urlencoding::encode(style),
            urlencoding::encode(tms),
            urlencoding::encode(&matrix),
            y,
            x,
            urlencoding::encode(format),
        )
    }

    /// Address of a tile of an XYZ service: the template of the manifest when it has `{z}`, `{x}`
    /// and `{y}`, the usual `z/x/y.jpg` otherwise.
    fn build_xyz_url(&self, z: u8, x: u32, y: u32) -> String {
        if self.cap.url.contains("{z}") {
            return self
                .cap
                .url
                .replace("{z}", &z.to_string())
                .replace("{x}", &x.to_string())
                .replace("{y}", &y.to_string());
        }
        format!("{}/{}/{}/{}.jpg", self.cap.url.trim_end_matches('/'), z, x, y)
    }

    fn fetch_image_url(&self, url: &str) -> std::result::Result<(Vec<u8>, u32), OrthoFailure> {
        let max_attempts = self.max_attempts();
        let mut attempts = 0_u32;
        loop {
            attempts += 1;
            let mut retry_after: Option<Duration> = None;
            let resp_res = {
                let _permit = self.scheduler.acquire(url);
                self.transport.get(url)
            };
            let failure = match resp_res {
                Ok(resp) if (200..300).contains(&resp.status) => {
                    if self.cap.blank_is_missing && is_blank_image(&resp.body) {
                        // Outside its territory: asking again gives the same blank.
                        return Err(OrthoFailure::new(
                            &self.manifest.name,
                            OrthoFailureKind::NotAnImage,
                            Some(resp.status),
                            attempts,
                        ));
                    }
                    if detect_image_extension(&resp.body).is_none() {
                        OrthoFailure::new(
                            &self.manifest.name,
                            OrthoFailureKind::NotAnImage,
                            Some(resp.status),
                            attempts,
                        )
                    } else {
                        return Ok((resp.body, attempts));
                    }
                }
                Ok(resp) if resp.status == 429 || (500..=599).contains(&resp.status) || resp.status == 408 => {
                    if resp.status == 429 {
                        let delay = parse_retry_after(resp.header("retry-after"));
                        self.scheduler.record_rate_limit_backoff(url, delay);
                        retry_after = Some(delay);
                    }
                    OrthoFailure::new(
                        &self.manifest.name,
                        OrthoFailureKind::Http,
                        Some(resp.status),
                        attempts,
                    )
                }
                Ok(resp) => {
                    return Err(OrthoFailure::new(
                        &self.manifest.name,
                        OrthoFailureKind::Http,
                        Some(resp.status),
                        attempts,
                    ));
                }
                Err(err) => {
                    let msg = err.to_string().to_ascii_lowercase();
                    let kind = if msg.contains("timeout") || msg.contains("timed out") {
                        OrthoFailureKind::Timeout
                    } else {
                        OrthoFailureKind::Network
                    };
                    OrthoFailure::new(&self.manifest.name, kind, None, attempts)
                }
            };
            if attempts >= max_attempts {
                return Err(failure);
            }
            let wait = retry_after
                .unwrap_or_else(|| Duration::from_secs(u64::from(attempts).min(3)));
            self.sleeper.sleep(wait);
        }
    }

    fn fetch_wmts_grid_tile(
        &self,
        tile: OrthoGridTile,
        target_pixels: u32,
    ) -> std::result::Result<(Vec<u8>, u32), OrthoFailure> {
        let extra_zoom: u8 = if target_pixels >= 1024 {
            2
        } else if target_pixels >= 512 {
            1
        } else {
            0
        };
        let desired_zoom = tile.level.saturating_add(extra_zoom);
        let z = self
            .cap
            .max_zoom
            .map(|mz| desired_zoom.min(mz))
            .unwrap_or(desired_zoom);
        if z < tile.level {
            return self.fetch_from_coarser_source(tile, z, target_pixels);
        }
        let shift = z - tile.level;
        let sub_count = 1_u32 << shift;
        let sub_px = 256_u32;
        let out_side = sub_count * sub_px;

        if sub_count == 1 {
            let url = match self.cap.protocol {
                ProtocolKind::Wmts => self.build_wmts_url(z, tile.x, tile.y),
                _ => self.build_xyz_url(z, tile.x, tile.y),
            };
            return self.fetch_image_url(&url);
        }

        let mut canvas = vec![128_u8; (out_side as usize) * (out_side as usize) * 3];
        let mut total_attempts = 0_u32;
        let mut any_ok = false;
        let mut first_err: Option<OrthoFailure> = None;

        for dy in 0..sub_count {
            for dx in 0..sub_count {
                let sx = tile.x * sub_count + dx;
                let sy = tile.y * sub_count + dy;
                let url = match self.cap.protocol {
                    ProtocolKind::Wmts => self.build_wmts_url(z, sx, sy),
                    _ => self.build_xyz_url(z, sx, sy),
                };
                match self.fetch_image_url(&url) {
                    Ok((bytes, attempts)) => {
                        total_attempts = total_attempts.saturating_add(attempts);
                        if let Ok((tw, th, rgb)) = decode_ortho_image(&bytes) {
                            any_ok = true;
                            let copy_w = tw.min(sub_px);
                            let copy_h = th.min(sub_px);
                            let dst_x0 = dx * sub_px;
                            let dst_y0 = dy * sub_px;
                            for r in 0..copy_h {
                                let src_off = (r * tw * 3) as usize;
                                let dst_off = (((dst_y0 + r) * out_side + dst_x0) * 3) as usize;
                                let row_len = (copy_w * 3) as usize;
                                if src_off + row_len <= rgb.len() && dst_off + row_len <= canvas.len() {
                                    canvas[dst_off..dst_off + row_len]
                                        .copy_from_slice(&rgb[src_off..src_off + row_len]);
                                }
                            }
                        }
                    }
                    Err(e) => {
                        total_attempts = total_attempts.saturating_add(e.attempts);
                        if first_err.is_none() {
                            first_err = Some(e);
                        }
                    }
                }
            }
        }

        if !any_ok {
            return Err(first_err.unwrap_or_else(|| {
                OrthoFailure::new(&self.manifest.name, OrthoFailureKind::Network, None, 1)
            }));
        }

        let png = encode_png_rgb(&canvas, out_side, out_side).map_err(|_| {
            OrthoFailure::new(&self.manifest.name, OrthoFailureKind::NotAnImage, None, 1)
        })?;
        Ok((png, total_attempts.max(1)))
    }

    /// A source whose finest zoom is coarser than the grid level: its tile over `tile` is asked
    /// for and the part that covers `tile` is enlarged (bilinear) to the size wanted.
    fn fetch_from_coarser_source(
        &self,
        tile: OrthoGridTile,
        z: u8,
        target_pixels: u32,
    ) -> std::result::Result<(Vec<u8>, u32), OrthoFailure> {
        let down = u32::from(tile.level - z).min(8);
        let (px, py) = (tile.x >> down, tile.y >> down);
        let url = match self.cap.protocol {
            ProtocolKind::Wmts => self.build_wmts_url(z, px, py),
            _ => self.build_xyz_url(z, px, py),
        };
        let cached = self.parents.lock().ok().and_then(|p| p.get(&url).cloned());
        let (bytes, attempts) = match cached {
            Some(bytes) => (bytes, 1),
            None => {
                let (bytes, attempts) = self.fetch_image_url(&url)?;
                if let Ok(mut parents) = self.parents.lock() {
                    if parents.len() >= 64 {
                        parents.clear();
                    }
                    parents.insert(url, bytes.clone());
                }
                (bytes, attempts)
            }
        };
        let not_image =
            || OrthoFailure::new(&self.manifest.name, OrthoFailureKind::NotAnImage, None, attempts);
        let (w, h, rgb) = decode_ortho_image(&bytes).map_err(|_| not_image())?;
        if w < 2 || h < 2 {
            return Err(not_image());
        }
        let span = f64::from(1_u32 << down);
        let (win_w, win_h) = (f64::from(w) / span, f64::from(h) / span);
        let x0 = f64::from(tile.x & ((1 << down) - 1)) * win_w;
        let y0 = f64::from(tile.y & ((1 << down) - 1)) * win_h;
        let side = target_pixels.max(1);
        let mut out = Vec::with_capacity((side * side * 3) as usize);
        for row in 0..side {
            let sy = (y0 + (f64::from(row) + 0.5) / f64::from(side) * win_h - 0.5)
                .clamp(0.0, f64::from(h - 1));
            let (r0, fy) = (sy.floor() as u32, sy.fract());
            let r1 = (r0 + 1).min(h - 1);
            for col in 0..side {
                let sx = (x0 + (f64::from(col) + 0.5) / f64::from(side) * win_w - 0.5)
                    .clamp(0.0, f64::from(w - 1));
                let (c0, fx) = (sx.floor() as u32, sx.fract());
                let c1 = (c0 + 1).min(w - 1);
                for k in 0..3 {
                    let at = |c: u32, r: u32| f64::from(rgb[((r * w + c) * 3 + k) as usize]);
                    let top = at(c0, r0) * (1.0 - fx) + at(c1, r0) * fx;
                    let bot = at(c0, r1) * (1.0 - fx) + at(c1, r1) * fx;
                    out.push((top * (1.0 - fy) + bot * fy).round() as u8);
                }
            }
        }
        let png = encode_png_rgb(&out, side, side).map_err(|_| not_image())?;
        Ok((png, attempts))
    }

    fn fetch_grid_tile_with_cache(
        &self,
        tile: OrthoGridTile,
        pixels: u32,
        use_coarse_cache: bool,
    ) -> GridTileOutcome {
        let max_side = self
            .cap
            .max_size
            .map(|[w, h]| w.min(h))
            .unwrap_or(pixels)
            .max(1);
        let full_side = pixels.min(max_side);
        let full_key = tile.cache_key(&self.cache_tag, full_side);
        let coarse_side = ORTHO_FALLBACK_TILE_PX.min(full_side);
        let has_coarse = coarse_side < full_side;
        let coarse_key = tile.cache_key(&self.cache_tag, coarse_side);

        let cache = self.cache.as_ref();
        if let Some((bytes, _)) = cache.and_then(|c| c.get(&full_key)) {
            return GridTileOutcome {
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
        let retry = cached_coarse.is_none() || self.claim_degraded_retry(tile);

        let Some(bbox) = tile.bbox() else {
            let served = cached_coarse.is_some();
            return GridTileOutcome {
                bytes: cached_coarse,
                cached: served,
                low_quality: served,
                improved: false,
                retries: 0,
                failure: (!served).then(|| {
                    OrthoFailure::new(&self.manifest.name, OrthoFailureKind::Network, None, 1)
                }),
            };
        };

        let mut full_failure: Option<OrthoFailure> = None;
        if retry {
            let full_res = match self.cap.protocol {
                ProtocolKind::Wms => {
                    let url = self.build_wms_url(&bbox, full_side, full_side);
                    self.fetch_image_url(&url)
                }
                ProtocolKind::Wmts | ProtocolKind::Xyz => {
                    self.fetch_wmts_grid_tile(tile, full_side)
                }
                _ => Err(OrthoFailure::new(
                    &self.manifest.name,
                    OrthoFailureKind::Network,
                    None,
                    1,
                )),
            };
            match full_res {
                Ok((bytes, attempts)) => {
                    if let Some(cache) = cache {
                        let _ = cache.put(&full_key, &bytes);
                        // The full-size copy makes the blurred one worthless.
                        if coarse_on_disk {
                            cache.discard(&coarse_key);
                        }
                        cache.clear_degraded(&full_key);
                    }
                    return GridTileOutcome {
                        bytes: Some(bytes),
                        cached: false,
                        low_quality: false,
                        improved: coarse_on_disk,
                        retries: attempts.saturating_sub(1),
                        failure: None,
                    };
                }
                Err(failure) => full_failure = Some(failure),
            }
            if let Some(bytes) = cached_coarse {
                // Nothing better arrived: the copy on disk is still the best this build has.
                return GridTileOutcome {
                    bytes: Some(bytes),
                    cached: true,
                    low_quality: true,
                    improved: false,
                    retries: 0,
                    failure: None,
                };
            }
        }

        if !has_coarse {
            return GridTileOutcome {
                bytes: None,
                cached: false,
                low_quality: false,
                improved: false,
                retries: full_failure
                    .as_ref()
                    .map_or(0, |failure| failure.attempts.saturating_sub(1)),
                failure: full_failure,
            };
        }
        let coarse_res = match self.cap.protocol {
            ProtocolKind::Wms => {
                let url = self.build_wms_url(&bbox, coarse_side, coarse_side);
                self.fetch_image_url(&url)
            }
            ProtocolKind::Wmts | ProtocolKind::Xyz => self.fetch_wmts_grid_tile(tile, coarse_side),
            _ => Err(OrthoFailure::new(
                &self.manifest.name,
                OrthoFailureKind::Network,
                None,
                1,
            )),
        };
        match coarse_res {
            Ok((bytes, attempts)) => {
                if let Some(cache) = cache {
                    let _ = cache.put(&coarse_key, &bytes);
                    // Whatever this build keeps of the tile is blurred: the note says that, so the
                    // next build with network asks for the full size again.
                    let _ = cache.mark_degraded(&coarse_key, full_side, coarse_side);
                }
                GridTileOutcome {
                    bytes: Some(bytes),
                    cached: false,
                    low_quality: true,
                    improved: false,
                    retries: attempts.saturating_sub(1),
                    failure: None,
                }
            }
            Err(failure) => GridTileOutcome {
                bytes: None,
                cached: false,
                low_quality: false,
                improved: false,
                retries: full_failure
                    .as_ref()
                    .map_or(0, |failed| failed.attempts.saturating_sub(1))
                    .saturating_add(failure.attempts.saturating_sub(1)),
                failure: Some(full_failure.unwrap_or(failure)),
            },
        }
    }
}

impl OrthoProvider for DeclarativeOrthoProvider {
    fn id(&self) -> &str {
        &self.manifest.id
    }

    fn name(&self) -> &str {
        &self.manifest.name
    }

    fn priority(&self) -> u8 {
        self.manifest.priority
    }

    fn supports_bbox(&self, bbox: &BoundingBox) -> bool {
        self.manifest.coverage.supports_bbox(bbox)
    }

    fn resolution_m(&self) -> f64 {
        self.cap.resolution_m
    }

    fn cache_tag(&self) -> &str {
        &self.cache_tag
    }

    fn attribution(&self) -> Option<CapabilityAttribution> {
        Some(CapabilityAttribution::from_manifest(&self.manifest, &self.cap))
    }

    fn fetch_ortho_tile(&self, tile: OrthoGridTile, pixels: u32) -> Result<Vec<u8>> {
        let bbox = tile
            .bbox()
            .ok_or_else(|| GeoError::InvalidBbox("invalid ortho grid tile".into()))?;
        if !self.supports_bbox(&bbox) {
            return Err(GeoError::UnsupportedRegion(format!(
                "orthophoto unavailable: {} does not cover bbox",
                self.manifest.name
            )));
        }
        let outcome = self.fetch_grid_tile_with_cache(tile, pixels.max(1), true);
        match outcome.bytes {
            Some(b) => Ok(b),
            None => Err(GeoError::OrthoUnavailable(outcome.failure.unwrap_or_else(|| {
                OrthoFailure::new(&self.manifest.name, OrthoFailureKind::Network, None, 1)
            }))),
        }
    }

    fn fetch_ortho_tiles_batch(
        &self,
        requests: &[OrthoPhotoRequestCompat],
        use_coarse_cache: bool,
    ) -> OrthoPhotoBatch {
        let mut photos: Vec<Option<std::result::Result<OrthoTilePhoto, GeoError>>> =
            (0..requests.len()).map(|_| None).collect();

        let mut needed: BTreeMap<OrthoGridTile, ()> = BTreeMap::new();
        for (index, request) in requests.iter().enumerate() {
            if !self.supports_bbox(&request.bbox) {
                photos[index] = Some(Err(GeoError::UnsupportedRegion(format!(
                    "orthophoto unavailable: {} does not cover bbox",
                    self.manifest.name
                ))));
                continue;
            }
            for tile in ortho_grid_tiles_covering(&request.bbox, request.level) {
                needed.insert(tile, ());
            }
        }
        let tiles: Vec<OrthoGridTile> = needed.into_keys().collect();
        let total = tiles.len();
        let outcomes: Mutex<Vec<Option<GridTileOutcome>>> =
            Mutex::new((0..total).map(|_| None).collect());
        let next = AtomicUsize::new(0);
        let workers = total.min(self.concurrency());

        std::thread::scope(|scope| {
            for _ in 0..workers {
                scope.spawn(|| loop {
                    let index = next.fetch_add(1, Ordering::SeqCst);
                    if index >= total {
                        break;
                    }
                    let res = self.fetch_grid_tile_with_cache(
                        tiles[index],
                        ORTHO_GRID_TILE_PIXELS,
                        use_coarse_cache,
                    );
                    if let Ok(mut guard) = outcomes.lock() {
                        guard[index] = Some(res);
                    }
                });
            }
        });

        let fetched: Vec<GridTileOutcome> = outcomes
            .into_inner()
            .unwrap_or_default()
            .into_iter()
            .map(|o| {
                o.unwrap_or_else(|| GridTileOutcome {
                    bytes: None,
                    cached: false,
                    low_quality: false,
                    improved: false,
                    retries: 0,
                    failure: Some(OrthoFailure::new(
                        &self.manifest.name,
                        OrthoFailureKind::Network,
                        None,
                        1,
                    )),
                })
            })
            .collect();

        let slot: HashMap<OrthoGridTile, usize> = tiles
            .iter()
            .enumerate()
            .map(|(i, t)| (*t, i))
            .collect();

        let mut grid = OrthoGridFetch {
            tiles: total as u32,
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
            if let Some(f) = &tile.failure {
                grid.failures.push(f.clone());
            }
        }

        let compose_round = self.compose_round();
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

            let mut images: Vec<OrthoGridImage> = Vec::with_capacity(round_tiles.len());
            for tile in &round_tiles {
                let Some(&idx) = slot.get(tile) else { continue };
                let Some(bytes) = fetched[idx].bytes.as_deref() else {
                    continue;
                };
                let Ok((width, height, rgb)) = decode_ortho_image(bytes) else {
                    continue;
                };
                images.push(OrthoGridImage {
                    tile: *tile,
                    width,
                    height,
                    rgb,
                });
            }

            for (offset, request) in chunk.iter().enumerate() {
                let pos = first + offset;
                if photos[pos].is_some() {
                    continue;
                }
                let covered = ortho_grid_tiles_covering(&request.bbox, request.level);
                let grid_tiles = covered.len() as u32;
                let mut grid_cached = 0_u32;
                let mut grid_missing = 0_u32;
                let mut retries = 0_u32;
                let mut low_quality = false;
                let mut first_failure: Option<OrthoFailure> = None;

                for tile in &covered {
                    let Some(&idx) = slot.get(tile) else {
                        grid_missing += 1;
                        continue;
                    };
                    let tile = &fetched[idx];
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
                    photos[pos] = Some(Err(GeoError::OrthoUnavailable(
                        first_failure.unwrap_or_else(|| {
                            OrthoFailure::new(&self.manifest.name, OrthoFailureKind::Network, None, 1)
                        }),
                    )));
                    continue;
                }

                let width = request.width.max(1);
                let height = request.height.max(1);
                photos[pos] = Some(
                    compose_ortho_photo(request, &images)
                    .map(|data| OrthoTilePhoto {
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
                );
            }
        }

        OrthoPhotoBatch {
            photos: photos
                .into_iter()
                .map(|p| {
                    p.unwrap_or_else(|| {
                        Err(GeoError::OrthoUnavailable(OrthoFailure::new(
                            &self.manifest.name,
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
}

/// Declarative elevation provider supporting WCS 2.0.1, WMS-R, and STAC GeoTIFFs.
pub struct DeclarativeElevationProvider {
    manifest: ProviderManifest,
    cap: CapabilitySpec,
    transport: Arc<dyn HttpTransport>,
    cache: Option<ElevationDiskCache>,
    scheduler: Arc<HostScheduler>,
    cache_tag: String,
    cogs: Mutex<HashMap<String, Arc<CogFile>>>,
}

impl DeclarativeElevationProvider {
    pub fn new(
        manifest: ProviderManifest,
        cap: CapabilitySpec,
        transport: Arc<dyn HttpTransport>,
        cache: Option<ElevationDiskCache>,
        scheduler: Arc<HostScheduler>,
    ) -> Self {
        let cache_tag = cap.effective_cache_tag(&manifest.id);
        scheduler.register_url_policy(&cap.url, HostPolicy::from_capability(&cap));
        Self {
            manifest,
            cap,
            transport,
            cache,
            scheduler,
            cache_tag,
            cogs: Mutex::new(HashMap::new()),
        }
    }

    /// Builds a WCS 2.0.1 `GetCoverage` URL (supporting `EPSG:4326` `SUBSETTINGCRS`/`SCALESIZE`).
    pub fn build_wcs_url(&self, bbox: &BoundingBox, target_resolution_m: f64) -> String {
        let coverage = self.cap.coverage_id.as_deref().unwrap_or("");
        let format = self.cap.format.as_deref().unwrap_or("image/tiff");
        let step_m = target_resolution_m.max(self.cap.resolution_m).max(0.5);
        let [max_w, max_h] = self.cap.max_size.unwrap_or([2048, 2048]);
        let width = ((bbox.width_m() / step_m).round() as u32).clamp(16, max_w);
        let height = ((bbox.height_m() / step_m).round() as u32).clamp(16, max_h);
        format!(
            "{}?SERVICE=WCS&VERSION=2.0.1&REQUEST=GetCoverage&COVERAGEID={}&SUBSETTINGCRS=http://www.opengis.net/def/crs/EPSG/0/4326&OUTPUTCRS=http://www.opengis.net/def/crs/EPSG/0/4326&SUBSET=x({:.6},{:.6})&SUBSET=y({:.6},{:.6})&SCALESIZE=x({}),y({})&FORMAT={}",
            self.cap.url.trim_end_matches('?'),
            urlencoding::encode(coverage),
            bbox.min_lon,
            bbox.max_lon,
            bbox.min_lat,
            bbox.max_lat,
            width,
            height,
            urlencoding::encode(format)
        )
    }

    /// Builds a WMS-R `GetMap` elevation URL (`image/geotiff` in `CRS:84` or `EPSG:4326`).
    pub fn build_wms_elevation_url(&self, bbox: &BoundingBox, target_resolution_m: f64) -> String {
        let layer = self.cap.layer.as_deref().unwrap_or("");
        let style = self.cap.style.as_deref().unwrap_or("normal");
        let format = self.cap.format.as_deref().unwrap_or("image/geotiff");
        let step_m = target_resolution_m.max(self.cap.resolution_m).max(1.0);
        let [max_w, max_h] = self.cap.max_size.unwrap_or([2048, 2048]);
        let width = ((bbox.width_m() / step_m).round() as u32).clamp(16, max_w);
        let height = ((bbox.height_m() / step_m).round() as u32).clamp(16, max_h);
        format!(
            "{}?SERVICE=WMS&VERSION=1.3.0&REQUEST=GetMap&LAYERS={}&STYLES={}&CRS=CRS:84&BBOX={:.6},{:.6},{:.6},{:.6}&WIDTH={}&HEIGHT={}&FORMAT={}",
            self.cap.url.trim_end_matches('?'),
            urlencoding::encode(layer),
            urlencoding::encode(style),
            bbox.min_lon,
            bbox.min_lat,
            bbox.max_lon,
            bbox.max_lat,
            width,
            height,
            urlencoding::encode(format)
        )
    }

    /// Builds a STAC `/items?bbox=...` query URL.
    pub fn build_stac_items_url(&self, bbox: &BoundingBox) -> String {
        let base = self.cap.url.trim_end_matches('/');
        if base.ends_with("/items") {
            format!(
                "{}?bbox={:.6},{:.6},{:.6},{:.6}",
                base, bbox.min_lon, bbox.min_lat, bbox.max_lon, bbox.max_lat
            )
        } else {
            format!(
                "{}/items?bbox={:.6},{:.6},{:.6},{:.6}",
                base, bbox.min_lon, bbox.min_lat, bbox.max_lon, bbox.max_lat
            )
        }
    }

    fn http_get(&self, url: &str) -> Result<HttpResponse> {
        let (resp, _) = self.scheduler.get_with_retries(
            self.transport.as_ref(),
            url,
            self.cap.max_attempts,
        )?;
        if !(200..300).contains(&resp.status) {
            return Err(GeoError::HttpError {
                status: Some(resp.status),
                url: url.to_string(),
                message: String::from_utf8_lossy(&resp.body).into_owned(),
            });
        }
        Ok(resp)
    }

    fn fetch_wcs_or_wms(
        &self,
        url: &str,
        bbox: &BoundingBox,
        proj: &LocalProjection,
    ) -> Result<FetchOutcome<ElevationGrid>> {
        let tag = format!("{}_wcs", self.cache_tag);
        let cache_key = ElevationDiskCache::cache_key(&self.manifest.id, &tag, bbox);
        if let Some(cache) = &self.cache {
            if let Some(grid) = cache.get(&cache_key, proj) {
                return Ok(FetchOutcome {
                    data: grid,
                    cache_hit: true,
                    source: format!("disk-cache:{}", cache.path_for(&cache_key).display()),
                    tiles: None,
                });
            }
        }

        let resp = self.http_get(url)?;
        // Parse GeoTIFF using PixelIsArea-aware `parse_mdt_tile` when possible, or fallback to
        // `parse_elevation_payload`.
        let grid = if resp.body.len() >= 4
            && ((resp.body[0] == b'I' && resp.body[1] == b'I' && resp.body[2] == 42 && resp.body[3] == 0)
                || (resp.body[0] == b'M' && resp.body[1] == b'M' && resp.body[2] == 0 && resp.body[3] == 42))
        {
            let raster = parse_mdt_tile(&resp.body)?;
            raster_to_local_grid(&raster, bbox, proj)?
        } else {
            parse_elevation_payload(&resp.body, proj, RasterCrs::GeographicDegrees)?
        };
        reject_empty_relief(&grid, &self.manifest.name)?;

        if let Some(cache) = &self.cache {
            let _ = cache.put(&cache_key, &grid, proj);
        }
        Ok(FetchOutcome {
            data: grid,
            cache_hit: false,
            source: url.to_string(),
            tiles: None,
        })
    }

    fn fetch_stac(
        &self,
        bbox: &BoundingBox,
        proj: &LocalProjection,
        target_resolution_m: f64,
    ) -> Result<FetchOutcome<ElevationGrid>> {
        let tag = format!("{}_stac", self.cache_tag);
        let cache_key = ElevationDiskCache::cache_key(&self.manifest.id, &tag, bbox);
        if let Some(cache) = &self.cache {
            if let Some(grid) = cache.get(&cache_key, proj) {
                return Ok(FetchOutcome {
                    data: grid,
                    cache_hit: true,
                    source: format!("disk-cache:{}", cache.path_for(&cache_key).display()),
                    tiles: None,
                });
            }
        }

        let items_url = self.build_stac_items_url(bbox);
        let resp = self.http_get(&items_url)?;

        // Support direct ASCII Grid / GeoTIFF in unit tests or static mirrors.
        let trimmed = resp.body.iter().find(|b| !b.is_ascii_whitespace()).copied();
        if trimmed != Some(b'{') {
            let grid = parse_elevation_payload(&resp.body, proj, RasterCrs::GeographicDegrees)?;
            if let Some(cache) = &self.cache {
                let _ = cache.put(&cache_key, &grid, proj);
            }
            return Ok(FetchOutcome {
                data: grid,
                cache_hit: false,
                source: items_url,
                tiles: None,
            });
        }

        let json: Value = serde_json::from_slice(&resp.body)
            .map_err(|e| GeoError::ParseError(format!("invalid STAC JSON: {e}")))?;
        let features = json
            .get("features")
            .and_then(|v| v.as_array())
            .ok_or_else(|| GeoError::ParseError("STAC response missing 'features' array".into()))?;

        let pattern = self.cap.asset_pattern.as_deref().unwrap_or(".tif");
        let mut asset_urls: Vec<String> = Vec::new();
        for feat in features {
            let Some(assets) = feat.get("assets").and_then(|v| v.as_object()) else {
                continue;
            };
            let picked = assets
                .iter()
                .find(|(k, _)| k.ends_with(pattern))
                .or_else(|| {
                    assets
                        .iter()
                        .find(|(k, _)| k.ends_with(".tif") || k.ends_with(".tiff"))
                });
            if let Some((_, asset_obj)) = picked {
                if let Some(href) = asset_obj.get("href").and_then(|h| h.as_str()) {
                    asset_urls.push(href.to_string());
                }
            }
        }
        if asset_urls.is_empty() {
            // No item over this box: the service has nothing here, which is not a failure of it.
            return Err(GeoError::UnsupportedRegion(format!(
                "no STAC elevation GeoTIFF assets matched pattern '{pattern}'"
            )));
        }

        let mut lv95_tiles = Vec::with_capacity(asset_urls.len());
        for url in &asset_urls {
            let tile_resp = self.http_get(url)?;
            let tiff = decode_geotiff(&tile_resp.body)?;
            lv95_tiles.push(tiff);
        }

        let step_m = target_resolution_m.max(self.cap.resolution_m).max(1.0);
        let grid = stitch_lv95_tiffs_to_local(&lv95_tiles, bbox, proj, step_m)?;
        if let Some(cache) = &self.cache {
            let _ = cache.put(&cache_key, &grid, proj);
        }
        Ok(FetchOutcome {
            data: grid,
            cache_hit: false,
            source: items_url,
            tiles: None,
        })
    }
}

impl GeoProvider for DeclarativeElevationProvider {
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
        self.cap.resolution_m
    }

    fn wide_area_resolution_m(&self) -> Option<f64> {
        let step = if self.cap.tiled { 25.0 } else { 5.0 };
        self.cap.serves_wide_area().then_some(step)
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
            return Err(GeoError::UnsupportedRegion(format!(
                "bbox outside {} coverage",
                self.manifest.name
            )));
        }
        if self.cap.tiled {
            return TiledRelief {
                provider_id: &self.manifest.id,
                provider_name: &self.manifest.name,
                cache_tag: &self.cache_tag,
                cap: &self.cap,
                transport: &self.transport,
                cache: self.cache.as_ref(),
                scheduler: &self.scheduler,
                cogs: &self.cogs,
            }
            .fetch(bbox, proj, target_resolution_m);
        }
        match self.cap.protocol {
            ProtocolKind::Wcs => {
                let url = self.build_wcs_url(bbox, target_resolution_m);
                self.fetch_wcs_or_wms(&url, bbox, proj)
            }
            ProtocolKind::Wms => {
                let url = self.build_wms_elevation_url(bbox, target_resolution_m);
                self.fetch_wcs_or_wms(&url, bbox, proj)
            }
            ProtocolKind::Stac => self.fetch_stac(bbox, proj, target_resolution_m),
            _ => Err(GeoError::UnsupportedRegion(format!(
                "elevation protocol {:?} not implemented for {}",
                self.cap.protocol, self.manifest.id
            ))),
        }
    }
}

/// A regional service asked about ground beyond its country answers a grid of zeros or of
/// no-data instead of an error: taken as relief, the stage comes out flat without a word. Such a
/// grid means "nothing here", so the next source is asked.
pub(crate) fn reject_empty_relief(grid: &ElevationGrid, provider: &str) -> Result<()> {
    let nodata = grid.no_data_value;
    let has_ground = grid.elevations.iter().any(|&v| {
        v.is_finite() && v != 0.0 && v.abs() < 9000.0 && nodata.is_none_or(|nd| v != nd)
    });
    if has_ground {
        Ok(())
    } else {
        Err(GeoError::UnsupportedRegion(format!(
            "{provider} has no relief data here"
        )))
    }
}

/// Resamples a geographic [`GeoRaster`] into an [`ElevationGrid`] in `proj` covering `bbox`.
pub(crate) fn raster_to_local_grid(
    raster: &crate::types::GeoRaster,
    bbox: &BoundingBox,
    proj: &LocalProjection,
) -> Result<ElevationGrid> {
    let [sw_x, sw_z] = proj.project(bbox.min_lat, bbox.min_lon);
    let [ne_x, ne_z] = proj.project(bbox.max_lat, bbox.max_lon);
    let [nw_x, nw_z] = proj.project(bbox.max_lat, bbox.min_lon);
    let [se_x, se_z] = proj.project(bbox.min_lat, bbox.max_lon);
    let x0 = sw_x.min(nw_x);
    let x1 = ne_x.max(se_x);
    let z0 = nw_z.min(ne_z);
    let z1 = sw_z.max(se_z);

    let (mid_lat, mid_lon) = bbox.center();
    let [cx, cz] = proj.project(mid_lat, mid_lon);
    let [ex, _] = proj.project(mid_lat, mid_lon + raster.d_lon);
    let [_, sz] = proj.project(mid_lat - raster.d_lat, mid_lon);
    let dx = (ex - cx).abs().max(0.25);
    let dz = (sz - cz).abs().max(0.25);

    let width = (((x1 - x0) / dx).ceil() as usize + 1).clamp(2, 4096);
    let height = (((z1 - z0) / dz).ceil() as usize + 1).clamp(2, 4096);
    let mut elevations = Vec::with_capacity(width * height);

    let [r_s, r_w, r_n, r_e] = raster.node_bounds_degrees();
    for row in 0..height {
        let z = z0 + row as f64 * dz;
        for col in 0..width {
            let x = x0 + col as f64 * dx;
            let (lat, lon) = proj.unproject(x, z);
            let clat = lat.clamp(r_s, r_n);
            let clon = lon.clamp(r_w, r_e);
            let v = raster.sample(clat, clon).unwrap_or(0.0);
            elevations.push(v);
        }
    }
    ElevationGrid::new(
        width,
        height,
        x0,
        z0,
        dx,
        dz,
        elevations,
        raster.no_data_value,
    )
}

/// Converts WGS84 `(lat, lon)` in decimal degrees to Swiss LV95 `(east_m, north_m)` using the
/// official swisstopo approximate polynomial formulas (< 0.1 m error across Switzerland).
pub fn wgs84_to_lv95(lat: f64, lon: f64) -> (f64, f64) {
    let phi = (lat * 3600.0 - 169_028.66) / 10_000.0;
    let lam = (lon * 3600.0 - 26_782.5) / 10_000.0;
    let east = 2_600_072.37
        + 211_455.93 * lam
        - 10_938.51 * lam * phi
        - 0.36 * lam * phi * phi
        - 44.54 * lam * lam * lam;
    let north = 1_200_147.07
        + 308_807.95 * phi
        + 3_745.25 * lam * lam
        + 76.63 * phi * phi
        - 194.56 * lam * lam * phi
        + 119.79 * phi * phi * phi;
    (east, north)
}

/// Resamples one or more Swiss LV95 (`EPSG:2056`) [`DecodedTiff`] tiles into a local [`ElevationGrid`].
pub(crate) fn stitch_lv95_tiffs_to_local(
    tiles: &[DecodedTiff],
    bbox: &BoundingBox,
    proj: &LocalProjection,
    step_m: f64,
) -> Result<ElevationGrid> {
    if tiles.is_empty() {
        return Err(GeoError::InvalidGrid("no LV95 tiles to stitch".into()));
    }
    let [sw_x, sw_z] = proj.project(bbox.min_lat, bbox.min_lon);
    let [ne_x, ne_z] = proj.project(bbox.max_lat, bbox.max_lon);
    let [nw_x, nw_z] = proj.project(bbox.max_lat, bbox.min_lon);
    let [se_x, se_z] = proj.project(bbox.min_lat, bbox.max_lon);
    let x0 = sw_x.min(nw_x);
    let x1 = ne_x.max(se_x);
    let z0 = nw_z.min(ne_z);
    let z1 = sw_z.max(se_z);

    let step = step_m.max(0.5);
    let width = (((x1 - x0) / step).ceil() as usize + 1).clamp(2, 4096);
    let height = (((z1 - z0) / step).ceil() as usize + 1).clamp(2, 4096);

    struct Lv95Tile<'a> {
        tiff: &'a DecodedTiff,
        west_e: f64,
        north_n: f64,
        east_e: f64,
        south_n: f64,
    }

    let boxes: Vec<Lv95Tile<'_>> = tiles
        .iter()
        .map(|tiff| {
            let half = if tiff.pixel_is_point { 0.0 } else { 0.5 };
            let west_e = tiff.tie[3] - tiff.tie[0] * tiff.scale[0] + half * tiff.scale[0];
            let north_n = tiff.tie[4] + tiff.tie[1] * tiff.scale[1] - half * tiff.scale[1];
            let east_e = west_e + (tiff.width.saturating_sub(1)) as f64 * tiff.scale[0];
            let south_n = north_n - (tiff.height.saturating_sub(1)) as f64 * tiff.scale[1];
            Lv95Tile {
                tiff,
                west_e,
                north_n,
                east_e,
                south_n,
            }
        })
        .collect();

    let mut elevations = Vec::with_capacity(width * height);
    let mut valid_sum = 0.0_f64;
    let mut valid_count = 0_usize;

    for row in 0..height {
        let z = z0 + row as f64 * step;
        for col in 0..width {
            let x = x0 + col as f64 * step;
            let (lat, lon) = proj.unproject(x, z);
            let (east, north) = wgs84_to_lv95(lat, lon);
            let mut sampled: Option<f32> = None;
            for tile in &boxes {
                let sx = tile.tiff.scale[0];
                let sy = tile.tiff.scale[1];
                if east < tile.west_e - 0.5 * sx
                    || east > tile.east_e + 0.5 * sx
                    || north < tile.south_n - 0.5 * sy
                    || north > tile.north_n + 0.5 * sy
                {
                    continue;
                }
                let fx = ((east - tile.west_e) / sx).clamp(0.0, (tile.tiff.width - 1) as f64);
                let fy = ((tile.north_n - north) / sy).clamp(0.0, (tile.tiff.height - 1) as f64);
                let c0 = fx.floor() as usize;
                let r0 = fy.floor() as usize;
                let c1 = (c0 + 1).min(tile.tiff.width - 1);
                let r1 = (r0 + 1).min(tile.tiff.height - 1);
                let tx = fx - c0 as f64;
                let ty = fy - r0 as f64;
                let get = |c: usize, r: usize| tile.tiff.values[r * tile.tiff.width + c];
                let v00 = get(c0, r0);
                let v10 = get(c1, r0);
                let v01 = get(c0, r1);
                let v11 = get(c1, r1);
                let ok = |v: f32| {
                    v.is_finite()
                        && v > -450.0
                        && v < 9000.0
                        && tile
                            .tiff
                            .no_data_value
                            .is_none_or(|nd| (v - nd).abs() > 1e-4 && v != nd)
                };
                if ok(v00) && ok(v10) && ok(v01) && ok(v11) {
                    let top = f64::from(v00) * (1.0 - tx) + f64::from(v10) * tx;
                    let bot = f64::from(v01) * (1.0 - tx) + f64::from(v11) * tx;
                    sampled = Some((top * (1.0 - ty) + bot * ty) as f32);
                    break;
                } else if ok(v00) {
                    sampled = Some(v00);
                    break;
                }
            }
            if let Some(v) = sampled {
                valid_sum += f64::from(v);
                valid_count += 1;
                elevations.push(v);
            } else {
                elevations.push(f32::NAN);
            }
        }
    }

    if valid_count == 0 {
        return Err(GeoError::InvalidGrid(
            "LV95 tiles did not cover the requested bounding box".into(),
        ));
    }
    let avg = (valid_sum / valid_count as f64) as f32;
    for v in &mut elevations {
        if !v.is_finite() {
            *v = avg;
        }
    }

    ElevationGrid::new(width, height, x0, z0, step, step, elevations, None)
}
