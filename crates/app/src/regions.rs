// SPDX-License-Identifier: AGPL-3.0-or-later

//! Offline regions behind `/api/regions/*`: catalog tree, one-at-a-time download queue with
//! progress, user settings, cache usage and the "which region covers this box" lookup.
//!
//! The catalog index and the extract transfers are handled by `core-geo`; this module only
//! serializes them for the interface, keeps the queue polite (a single transfer at a time, as
//! Geofabrik asks) and remembers the user's choices in `<config>/terracorsa/settings.json`.

use std::collections::{HashSet, VecDeque};
use std::io;
use std::net::TcpStream;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex, MutexGuard, OnceLock, Weak};
use std::thread::JoinHandle;
use std::time::{SystemTime, UNIX_EPOCH};

use serde::{Deserialize, Serialize};
use serde_json::{json, Value};

use terracorsa_core_geo::providers::cache::default_geo_cache_dir;
use terracorsa_core_geo::providers::http::{CurlHttpTransport, HttpMethod, HttpTransport};
use terracorsa_core_geo::providers::regions::{
    human_bytes, ChunkStats, DownloadProgress, RegionCatalog, RegionDownloader, RegionState,
    RegionStatus, RegionStore, RegionSuggestion,
};
use terracorsa_core_geo::BoundingBox;
use terracorsa_core_geo::GeoError;
use terracorsa_pipeline::{
    normalize_horizon_km, PhotoResolution, ResourceProfile, TreeDensity, DEFAULT_HORIZON_KM,
};

use crate::http::{write_json_response, HttpRequest};

/// Seconds in a day; the update check runs at most once per window.
pub const DAY_SECS: u64 = 86_400;

const WEEK_SECS: u64 = 7 * DAY_SECS;
const MONTH_SECS: u64 = 31 * DAY_SECS;
const BYTES_PER_MB: u64 = 1024 * 1024;

/// One re-chunk at a time: a second pass rewrites the same `<region>/cells` folder.
static RECHUNK_LOCK: Mutex<()> = Mutex::new(());

/// Cache parts the interface can show and empty, with their Spanish labels.
const CACHE_PARTS: [(&str, &str); 5] = [
    ("regions", "Regiones"),
    ("elevation", "Relieve"),
    ("ortho", "Fotos aéreas"),
    ("overpass", "Overpass"),
    ("textures", "Texturas"),
];

/// How often installed regions are refreshed in the background.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum UpdatePeriod {
    Never,
    Weekly,
    #[default]
    Monthly,
}

impl UpdatePeriod {
    pub fn parse_wire(raw: &str) -> Option<Self> {
        match raw.trim().to_ascii_lowercase().as_str() {
            "never" => Some(Self::Never),
            "weekly" => Some(Self::Weekly),
            "monthly" => Some(Self::Monthly),
            _ => None,
        }
    }

    pub fn wire(self) -> &'static str {
        match self {
            Self::Never => "never",
            Self::Weekly => "weekly",
            Self::Monthly => "monthly",
        }
    }

    fn max_age_secs(self) -> Option<u64> {
        match self {
            Self::Never => None,
            Self::Weekly => Some(WEEK_SECS),
            Self::Monthly => Some(MONTH_SECS),
        }
    }
}

/// What to do when the requested area is not covered by a downloaded region.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum WhenUncovered {
    #[default]
    Ask,
    AutoDownload,
    TryOnline,
}

impl WhenUncovered {
    pub fn parse_wire(raw: &str) -> Option<Self> {
        match raw.trim().to_ascii_lowercase().as_str() {
            "ask" => Some(Self::Ask),
            "auto_download" => Some(Self::AutoDownload),
            "try_online" => Some(Self::TryOnline),
            _ => None,
        }
    }

    pub fn wire(self) -> &'static str {
        match self {
            Self::Ask => "ask",
            Self::AutoDownload => "auto_download",
            Self::TryOnline => "try_online",
        }
    }
}

/// Last area the user worked on, restored on the next start.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct LastZone {
    #[serde(default)]
    pub preset: String,
    #[serde(default)]
    pub name: String,
    /// `[min_lat, min_lon, max_lat, max_lon]`.
    pub bbox: [f64; 4],
    #[serde(default)]
    pub points: Vec<[f64; 2]>,
}

impl LastZone {
    /// Rejects boxes that do not describe a real WGS84 area.
    pub fn is_valid(&self) -> bool {
        let [min_lat, min_lon, max_lat, max_lon] = self.bbox;
        let finite = |value: f64| value.is_finite();
        finite(min_lat)
            && finite(min_lon)
            && finite(max_lat)
            && finite(max_lon)
            && (-90.0..=90.0).contains(&min_lat)
            && (-90.0..=90.0).contains(&max_lat)
            && (-180.0..=180.0).contains(&min_lon)
            && (-180.0..=180.0).contains(&max_lon)
            && min_lat < max_lat
            && min_lon < max_lon
            && self.points.len() <= 256
            && self.points.iter().all(|[lat, lon]| {
                finite(*lat)
                    && finite(*lon)
                    && (-90.0..=90.0).contains(lat)
                    && (-180.0..=180.0).contains(lon)
            })
    }
}

/// Contents of `<config>/terracorsa/settings.json`.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Settings {
    #[serde(default)]
    pub update_period: UpdatePeriod,
    #[serde(default)]
    pub when_uncovered: WhenUncovered,
    /// Download the CC0 photographic textures on the first run, in the background.
    #[serde(default = "default_true")]
    pub download_textures_on_start: bool,
    /// UI language ("es" or "en"); None lets the client auto-detect.
    #[serde(default)]
    pub language: Option<String>,
    /// Optional custom cache directory applied on the next app start.
    #[serde(default)]
    pub cache_dir: Option<String>,
    /// Optional limit (in MiB) for transient cache files (`ortho_`, `elev_`, `osm_`).
    #[serde(default)]
    pub cache_limit_mb: Option<u64>,
    /// Save downloaded aerial photos in disk cache.
    #[serde(default = "default_true")]
    pub cache_ortho: bool,
    /// Save downloaded elevation grids in disk cache.
    #[serde(default = "default_true")]
    pub cache_elevation: bool,
    /// Near-route aerial photo resolution (`normal` or `high`).
    #[serde(default)]
    pub photo_resolution: PhotoResolution,
    /// Tree placement density (`low`, `normal`, or `high`).
    #[serde(default)]
    pub tree_density: TreeDensity,
    /// Outer landscape horizon radius in km (`1`, `3`, `5`, `8` or `12`).
    #[serde(default = "default_horizon_km")]
    pub horizon_km: u32,
    /// Resource profile of the build (`low`, `medium` or `fast`), kept so the app opens with the
    /// one the user last chose.
    #[serde(
        default,
        deserialize_with = "deserialize_profile",
        serialize_with = "serialize_profile"
    )]
    pub profile: ResourceProfile,
    /// Complete OSM with the IGN's official road network. Off by default: the first build in an
    /// area can take up to two minutes longer.
    #[serde(default)]
    pub official_roads: bool,
    /// Complete OSM's buildings out of the Catastro (floors and the houses OSM never mapped).
    /// On by default: what OSM does not map is exactly the town that comes out empty.
    #[serde(default = "default_true")]
    pub fill_catastro_buildings: bool,
    /// Experimental: replace the ground and road meshes of the corridor with a single surface mesh
    /// per tile. On by default while the new surface core is being tested.
    #[serde(default = "default_true")]
    pub surface_core: bool,
    /// When the background update check last ran (internal, not part of the public settings).
    #[serde(default)]
    pub last_update_check_unix: Option<u64>,
    /// Last zone, so the app opens where the user left it instead of a fixed preset.
    #[serde(default)]
    pub last_zone: Option<LastZone>,
}

fn default_true() -> bool {
    true
}

fn default_horizon_km() -> u32 {
    DEFAULT_HORIZON_KM
}

/// The profile is stored under its CLI name (`low`, `medium`, `fast`), the same one the interface
/// reads and the build request carries.
fn serialize_profile<S: serde::Serializer>(
    profile: &ResourceProfile,
    serializer: S,
) -> Result<S::Ok, S::Error> {
    serializer.serialize_str(profile.cli_name())
}

/// An old settings file without the field, or with a profile this version does not know, opens
/// with the default one instead of failing to load every other setting.
fn deserialize_profile<'de, D: serde::Deserializer<'de>>(
    deserializer: D,
) -> Result<ResourceProfile, D::Error> {
    let raw = Option::<Value>::deserialize(deserializer)?;
    Ok(raw
        .as_ref()
        .and_then(Value::as_str)
        .and_then(|name| name.parse::<ResourceProfile>().ok())
        .unwrap_or_default())
}

impl Default for Settings {
    fn default() -> Self {
        Self {
            update_period: UpdatePeriod::Monthly,
            when_uncovered: WhenUncovered::Ask,
            download_textures_on_start: true,
            language: None,
            cache_dir: None,
            cache_limit_mb: None,
            cache_ortho: true,
            cache_elevation: true,
            photo_resolution: PhotoResolution::Normal,
            tree_density: TreeDensity::Normal,
            horizon_km: DEFAULT_HORIZON_KM,
            profile: ResourceProfile::Medium,
            official_roads: false,
            fill_catastro_buildings: true,
            surface_core: true,
            last_update_check_unix: None,
            last_zone: None,
        }
    }
}

/// Current Unix time in seconds.
pub fn unix_now() -> u64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map(|elapsed| elapsed.as_secs())
        .unwrap_or(0)
}

/// Parses a `YYYY-MM-DD` date (Geofabrik's data date) into Unix seconds at midnight UTC.
pub fn parse_iso_date_unix(date: &str) -> Option<u64> {
    let mut parts = date.trim().split('-');
    let year: i64 = parts.next()?.parse().ok()?;
    let month: u32 = parts.next()?.parse().ok()?;
    let day: u32 = parts.next()?.parse().ok()?;
    if parts.next().is_some() || !(1..=12).contains(&month) || !(1..=31).contains(&day) {
        return None;
    }
    let days = days_from_civil(year, month, day);
    u64::try_from(days).ok().map(|days| days * DAY_SECS)
}

/// Days since 1970-01-01 for a proleptic Gregorian date (Howard Hinnant's `days_from_civil`).
fn days_from_civil(year: i64, month: u32, day: u32) -> i64 {
    let year = if month <= 2 { year - 1 } else { year };
    let era = if year >= 0 { year } else { year - 399 } / 400;
    let year_of_era = year - era * 400;
    let month = i64::from(month);
    let day_of_year = (153 * (month + if month > 2 { -3 } else { 9 }) + 2) / 5 + i64::from(day) - 1;
    let day_of_era = year_of_era * 365 + year_of_era / 4 - year_of_era / 100 + day_of_year;
    era * 146_097 + day_of_era - 719_468
}

/// True when the background check should run: at most once a day.
pub fn should_check_updates(last_check_unix: Option<u64>, now_unix: u64) -> bool {
    last_check_unix.is_none_or(|last| now_unix.saturating_sub(last) >= DAY_SECS)
}

/// True when a region's data is older than the chosen period and the daily check is due.
pub fn should_refresh(
    data_date: Option<&str>,
    period: UpdatePeriod,
    last_check_unix: Option<u64>,
    now_unix: u64,
) -> bool {
    let Some(max_age) = period.max_age_secs() else {
        return false;
    };
    if !should_check_updates(last_check_unix, now_unix) {
        return false;
    }
    let Some(data_unix) = data_date.and_then(parse_iso_date_unix) else {
        return false;
    };
    now_unix.saturating_sub(data_unix) > max_age
}

/// Transfer slots: one active download plus the regions waiting for their turn.
#[derive(Debug, Default)]
struct DownloadQueue {
    active: Option<String>,
    pending: VecDeque<String>,
    /// Flag of the transfer in flight: raising it stops the download and deletes its partial.
    cancel: Option<Arc<AtomicBool>>,
}

impl DownloadQueue {
    /// Queues `id` unless it is already active or waiting. Returns `false` in that case.
    fn enqueue(&mut self, id: &str) -> bool {
        if self.holds(id) {
            return false;
        }
        self.pending.push_back(id.to_string());
        true
    }

    fn holds(&self, id: &str) -> bool {
        self.active.as_deref() == Some(id) || self.pending.iter().any(|queued| queued == id)
    }

    /// Moves the next waiting region to the single active slot, if it is free.
    fn start_next(&mut self) -> Option<String> {
        if self.active.is_some() {
            return None;
        }
        self.active = self.pending.pop_front();
        if self.active.is_some() {
            self.cancel = Some(Arc::new(AtomicBool::new(false)));
        }
        self.active.clone()
    }

    fn finish(&mut self) {
        self.active = None;
        self.cancel = None;
    }

    /// Asks the transfer of `id` to stop, or drops it from the waiting list. True when there was
    /// something to stop.
    fn cancel(&mut self, id: &str) -> bool {
        let mut cancelled = false;
        if self.pending.iter().any(|queued| queued == id) {
            self.pending.retain(|queued| queued != id);
            cancelled = true;
        }
        if self.active.as_deref() == Some(id) {
            if let Some(flag) = &self.cancel {
                flag.store(true, Ordering::Relaxed);
            }
            cancelled = true;
        }
        cancelled
    }

    /// Flag of the transfer in flight, for the downloader.
    fn cancel_flag(&self) -> Option<Arc<AtomicBool>> {
        self.cancel.clone()
    }

    fn queued_ids(&self) -> Vec<String> {
        self.pending.iter().cloned().collect()
    }

    fn holds_any(&self) -> bool {
        self.active.is_some() || !self.pending.is_empty()
    }
}

#[derive(Debug)]
struct Inner {
    catalog: Option<RegionCatalog>,
    settings: Option<Settings>,
    queue: DownloadQueue,
    progress: Option<DownloadProgress>,
    worker: Option<JoinHandle<()>>,
    self_ref: Weak<RegionsHub>,
    /// Regions whose cells are being rebuilt right now: a second request is not started again.
    chunking: HashSet<String>,
}

impl Default for Inner {
    fn default() -> Self {
        Self {
            catalog: None,
            settings: None,
            queue: DownloadQueue::default(),
            progress: None,
            worker: None,
            self_ref: Weak::new(),
            chunking: HashSet::new(),
        }
    }
}

/// State of the cached Geofabrik index after an attempt to load (and maybe refresh) it.
#[derive(Debug, Clone, Default)]
struct CatalogState {
    available: bool,
    stale: bool,
    error: Option<String>,
    count: usize,
}

/// Orders a single extract transfer even when several regions are requested at once.
struct ActiveDownload {
    id: String,
    downloaded: u64,
    total: Option<u64>,
    fraction: Option<f64>,
}

/// Shared offline-region manager used by the HTTP handlers and the background worker.
pub struct RegionsHub {
    cache_dir: PathBuf,
    config_dir: PathBuf,
    transport: Arc<dyn HttpTransport>,
    inner: Mutex<Inner>,
    /// Serializes the slow catalog load/refresh without holding the state lock.
    catalog_lock: Mutex<()>,
    /// Serializes automatic cache pruning across concurrent requests.
    prune_lock: Mutex<()>,
}

impl RegionsHub {
    /// Builds the hub and links it back to itself so downloads can spawn their worker.
    pub fn new(
        cache_dir: impl Into<PathBuf>,
        config_dir: impl Into<PathBuf>,
        transport: Arc<dyn HttpTransport>,
    ) -> Arc<Self> {
        let hub = Arc::new(Self {
            cache_dir: cache_dir.into(),
            config_dir: config_dir.into(),
            transport,
            inner: Mutex::new(Inner::default()),
            catalog_lock: Mutex::new(()),
            prune_lock: Mutex::new(()),
        });
        hub.lock().self_ref = Arc::downgrade(&hub);
        hub
    }

    /// Hub rooted at the user's real cache (respecting `TERRACORSA_CACHE_DIR` first, then
    /// a valid saved `settings.cache_dir`) and configuration folders.
    pub fn open_default() -> Arc<Self> {
        let config_dir = default_config_dir();
        let cache_dir = resolve_effective_cache_dir(&config_dir);
        Self::new(
            cache_dir,
            config_dir,
            Arc::new(CurlHttpTransport {
                connect_timeout: std::time::Duration::from_secs(10),
                max_time: std::time::Duration::from_secs(300),
                user_agent: format!(
                    "TerraCorsa/{} (https://terracorsa.org; AGPL-3.0-or-later)",
                    env!("CARGO_PKG_VERSION")
                ),
            }),
        )
    }

    pub fn cache_dir(&self) -> &Path {
        &self.cache_dir
    }

    pub fn config_dir(&self) -> &Path {
        &self.config_dir
    }

    pub fn store(&self) -> RegionStore {
        RegionStore::from_cache_dir(&self.cache_dir)
    }

    fn lock(&self) -> MutexGuard<'_, Inner> {
        self.inner.lock().unwrap_or_else(|error| error.into_inner())
    }

    fn settings_path(&self) -> PathBuf {
        self.config_dir.join("settings.json")
    }

    /// User settings, with the documented defaults when the file is missing or unreadable.
    pub fn settings(&self) -> Settings {
        if let Some(settings) = self.lock().settings.clone() {
            return settings;
        }
        let mut settings = std::fs::read_to_string(self.settings_path())
            .ok()
            .and_then(|raw| serde_json::from_str::<Settings>(&raw).ok())
            .unwrap_or_default();
        settings.horizon_km = normalize_horizon_km(settings.horizon_km);
        self.lock().settings = Some(settings.clone());
        settings
    }

    /// Persists the settings atomically (temp file + rename in the config folder).
    pub fn save_settings(&self, settings: &Settings) -> io::Result<()> {
        std::fs::create_dir_all(&self.config_dir)?;
        let mut normalized = settings.clone();
        normalized.horizon_km = normalize_horizon_km(normalized.horizon_km);
        let target = self.settings_path();
        let tmp = self
            .config_dir
            .join(format!("settings.{}.tmp", std::process::id()));
        let raw = serde_json::to_vec_pretty(&normalized).map_err(io::Error::other)?;
        std::fs::write(&tmp, &raw)?;
        let _ = std::fs::remove_file(&target);
        std::fs::rename(&tmp, &target)?;
        self.lock().settings = Some(normalized);
        Ok(())
    }

    fn settings_view(&self) -> Value {
        let settings = self.settings();
        let configured_cache_dir = settings
            .cache_dir
            .clone()
            .filter(|raw| !raw.trim().is_empty());
        json!({
            "update_period": settings.update_period.wire(),
            "when_uncovered": settings.when_uncovered.wire(),
            "download_textures_on_start": settings.download_textures_on_start,
            "language": settings.language,
            "cache_dir": configured_cache_dir,
            "effective_cache_dir": self.cache_dir.display().to_string(),
            "cache_limit_mb": settings.cache_limit_mb,
            "cache_ortho": settings.cache_ortho,
            "cache_elevation": settings.cache_elevation,
            "photo_resolution": settings.photo_resolution.wire(),
            "tree_density": settings.tree_density.wire(),
            "horizon_km": normalize_horizon_km(settings.horizon_km),
            "profile": settings.profile.cli_name(),
            "official_roads": settings.official_roads,
            "fill_catastro_buildings": settings.fill_catastro_buildings,
            "surface_core": settings.surface_core,
            "last_zone": settings.last_zone,
        })
    }

    /// Loads the cached catalog and refreshes it when it is missing or a week old.
    fn ensure_catalog(&self) -> CatalogState {
        if let Some(state) = self.catalog_state_if_fresh() {
            return state;
        }
        let _slow = self
            .catalog_lock
            .lock()
            .unwrap_or_else(|error| error.into_inner());
        if let Some(state) = self.catalog_state_if_fresh() {
            return state;
        }
        let mut catalog = RegionCatalog::new(&self.cache_dir);
        let mut error = None;
        if let Err(load_error) = catalog.load() {
            error = Some(load_error.to_string());
        }
        if catalog.needs_refresh() {
            if let Err(refresh_error) = catalog.refresh(&*self.transport) {
                error.get_or_insert(refresh_error.to_string());
            }
        }
        self.finish_catalog_load(catalog, error)
    }

    /// Loads the catalog from disk only: no request is made, so offline callers stay offline.
    fn ensure_catalog_cached(&self) -> CatalogState {
        if let Some(state) = self.catalog_state_if_fresh() {
            return state;
        }
        let _slow = self
            .catalog_lock
            .lock()
            .unwrap_or_else(|error| error.into_inner());
        if let Some(state) = self.catalog_state_if_fresh() {
            return state;
        }
        let mut catalog = RegionCatalog::new(&self.cache_dir);
        let error = catalog
            .load()
            .err()
            .map(|load_error| load_error.to_string());
        self.finish_catalog_load(catalog, error)
    }

    fn finish_catalog_load(&self, catalog: RegionCatalog, error: Option<String>) -> CatalogState {
        let state = CatalogState {
            available: !catalog.regions().is_empty(),
            stale: catalog.needs_refresh(),
            error,
            count: catalog.regions().len(),
        };
        self.lock().catalog = Some(catalog);
        state
    }

    fn catalog_state_if_fresh(&self) -> Option<CatalogState> {
        let inner = self.lock();
        let catalog = inner.catalog.as_ref()?;
        if catalog.needs_refresh() {
            return None;
        }
        Some(CatalogState {
            available: !catalog.regions().is_empty(),
            stale: false,
            error: None,
            count: catalog.regions().len(),
        })
    }

    /// Full Geofabrik tree (flat, with `parent` links) plus the local state of every region.
    pub fn catalog_view(&self) -> Value {
        let state = self.ensure_catalog();
        let store = self.store();
        let installed: Vec<(String, RegionState)> = store
            .installed_ids()
            .into_iter()
            .filter_map(|id| store.read_state(&id).map(|state| (id, state)))
            .collect();
        let mut regions = Vec::new();
        {
            let inner = self.lock();
            let chunking = inner.chunking.clone();
            if let Some(catalog) = inner.catalog.as_ref() {
                for region in catalog.regions() {
                    let local = installed
                        .iter()
                        .find(|(id, _)| id == &region.id)
                        .map(|(_, state)| state);
                    regions.push(json!({
                        "id": region.id,
                        "name": region.name,
                        "parent": region.parent(),
                        // The size of an installed region is on disk even when the Geofabrik index
                        // does not carry it and no `HEAD` has measured it yet.
                        "size_bytes": catalog.size_bytes(&region.id).or_else(|| {
                            local.and_then(|state| state.size_bytes)
                        }),
                        "state": region_state(local, chunking.contains(&region.id)),
                        "status": local.map(|state| status_wire(state.status)),
                        "data_date": local.and_then(|state| state.data_date.clone()),
                    }));
                }
            }
        }
        json!({
            "available": state.available,
            "stale": state.stale,
            "count": state.count,
            "error": state.error,
            "regions": regions,
        })
    }

    /// Installed regions, the queue and the active transfer with its progress.
    pub fn status_view(&self) -> Value {
        let store = self.store();
        let chunking = self.lock().chunking.clone();
        let mut regions = Vec::new();
        for id in store.installed_ids() {
            let state = store.read_state(&id);
            let meta = store.read_region_meta(&id);
            let (cells, cells_bytes) = store.cells_usage(&id);
            let pbf_bytes = std::fs::metadata(store.pbf_path(&id))
                .map(|meta| meta.len())
                .unwrap_or(0);
            regions.push(json!({
                "id": id,
                "name": meta.map(|meta| meta.name).unwrap_or_else(|| id.clone()),
                "state": region_state(state.as_ref(), chunking.contains(&id)),
                "status": state.as_ref().map(|state| status_wire(state.status)),
                "progress": self.progress_fraction(&id),
                "data_date": state.as_ref().and_then(|state| state.data_date.clone()),
                "downloaded_on": state.as_ref().and_then(|state| state.downloaded_on()),
                "size_bytes": state.as_ref().and_then(|state| state.size_bytes).or(Some(pbf_bytes)),
                "cells": cells,
                "cells_bytes": cells_bytes,
                "error": state.as_ref().and_then(|state| state.error.clone()),
                "warnings": state.as_ref().map(|state| state.warnings.clone()).unwrap_or_default(),
                "filter_version": state.as_ref().map(|state| state.filter_version).unwrap_or(0),
                // Only a region that is there and works offers to rebuild its cells: a failed
                // download has nothing to re-chunk.
                "needs_rechunk": state
                    .as_ref()
                    .is_some_and(|state| state.is_ready() && state.is_chunk_filter_stale()),
                "chunking": chunking.contains(&id),
            }));
        }
        let last_check = self.settings().last_update_check_unix;
        let (active, queued) = {
            let inner = self.lock();
            let active = inner.queue.active.as_ref().map(|id| {
                let progress = inner.progress;
                let downloaded = progress.map(|progress| progress.downloaded).unwrap_or(0);
                // curl only reports the real total when it finishes; the catalog usually knows it.
                let total = progress.and_then(|progress| progress.total).or_else(|| {
                    inner
                        .catalog
                        .as_ref()
                        .and_then(|catalog| catalog.size_bytes(id))
                });
                let fraction = total
                    .filter(|total| *total > 0)
                    .map(|total| (downloaded as f64 / total as f64).clamp(0.0, 1.0));
                ActiveDownload {
                    id: id.clone(),
                    downloaded,
                    total,
                    fraction,
                }
            });
            let queued = inner.queue.queued_ids();
            (active, queued)
        };
        json!({
            "cache_dir": self.cache_dir.display().to_string(),
            "regions": regions,
            "active": active.map(|active| json!({
                "id": active.id,
                "downloaded": active.downloaded,
                "downloaded_human": human_bytes(active.downloaded),
                "total": active.total,
                "total_human": active.total.map(human_bytes),
                "fraction": active.fraction,
            })),
            "queued": queued,
            "settings": self.settings_view(),
            "last_update_check_unix": last_check,
        })
    }

    /// Size of a `.pbf` extract: from the size cache, or a single `HEAD` that is cached afterwards.
    pub fn region_size(&self, id: &str) -> Result<Option<u64>, String> {
        let state = self.ensure_catalog();
        if !state.available {
            return Err(state
                .error
                .unwrap_or_else(|| "el índice de Geofabrik no está disponible".to_string()));
        }
        let (cached, url) = {
            let inner = self.lock();
            let catalog = inner
                .catalog
                .as_ref()
                .ok_or_else(|| "el índice de Geofabrik no está disponible".to_string())?;
            let region = catalog
                .get(id)
                .ok_or_else(|| format!("la región '{id}' no existe en el índice de Geofabrik"))?;
            (catalog.size_bytes(id), region.pbf_url.clone())
        };
        if let Some(bytes) = cached {
            return Ok(Some(bytes));
        }
        let response = self
            .transport
            .request(HttpMethod::Head, &url, None, &[])
            .map_err(|error| format!("no se pudo consultar el tamaño de '{id}': {error}"))?;
        if !(200..300).contains(&response.status) {
            return Err(format!(
                "no se pudo consultar el tamaño de '{id}' (HTTP {})",
                response.status
            ));
        }
        let Some(bytes) = response
            .header("content-length")
            .and_then(|value| value.trim().parse::<u64>().ok())
        else {
            return Ok(None);
        };
        if let Some(catalog) = self.lock().catalog.as_mut() {
            let _ = catalog.record_size(id, bytes);
        }
        Ok(Some(bytes))
    }

    /// Completion of the transfer in flight, when `id` is the one being downloaded.
    fn progress_fraction(&self, id: &str) -> Option<f64> {
        let inner = self.lock();
        if inner.queue.active.as_deref() != Some(id) {
            return None;
        }
        let downloaded = inner.progress.map(|progress| progress.downloaded).unwrap_or(0);
        let total = inner
            .progress
            .and_then(|progress| progress.total)
            .or_else(|| inner.catalog.as_ref().and_then(|catalog| catalog.size_bytes(id)))?;
        (total > 0).then(|| (downloaded as f64 / total as f64).clamp(0.0, 1.0))
    }

    /// Re-chunks a downloaded region with the current chunk filter, without downloading it again.
    pub fn rechunk_region(&self, id: &str) -> Result<ChunkStats, String> {
        let store = self.store();
        let region = store
            .read_region_meta(id)
            .ok_or_else(|| format!("la región '{id}' no está descargada"))?;
        if !store.pbf_path(id).is_file() {
            return Err(format!(
                "falta el extracto de '{id}'; vuelve a descargar la región con `terracorsa regions download {id}`"
            ));
        }
        // Two passes over the same `<region>/cells` folder must not overlap.
        let _guard = RECHUNK_LOCK
            .lock()
            .unwrap_or_else(|error| error.into_inner());
        let downloader = RegionDownloader::new(store, Arc::clone(&self.transport));
        downloader
            .chunk_existing(&region)
            .map_err(|error| error.to_string())
    }

    /// Runs [`Self::rechunk_region`] on its own thread; chunking a big extract takes minutes.
    ///
    /// Returns `true` when this call started the pass and `false` when the region was already
    /// being re-chunked or waiting for its turn: five clicks in a row rebuild the cells once.
    pub fn rechunk_region_in_background(self: &Arc<Self>, id: String) -> Result<bool, String> {
        let store = self.store();
        if !store.region_dir(&id).is_dir() {
            return Err(format!("la región '{id}' no está descargada"));
        }
        if !store.pbf_path(&id).is_file() {
            return Err(format!(
                "falta el extracto de '{id}'; vuelve a descargar la región con `terracorsa regions download {id}`"
            ));
        }
        {
            let mut inner = self.lock();
            if !inner.chunking.insert(id.clone()) {
                return Ok(false);
            }
        }
        let hub = Arc::clone(self);
        std::thread::spawn(move || {
            if let Err(error) = hub.rechunk_region(&id) {
                tracing::warn!("no se pudo volver a trocear la región '{id}': {error}");
            }
            hub.lock().chunking.remove(&id);
        });
        Ok(true)
    }

    /// True while the cells of `id` are being rebuilt.
    pub fn is_rechunking(&self, id: &str) -> bool {
        self.lock().chunking.contains(id)
    }

    /// Queues a region for download and starts the background worker when it is idle.
    pub fn enqueue_download(self: &Arc<Self>, id: &str) -> Result<(bool, usize), String> {
        let state = self.ensure_catalog();
        if !state.available {
            return Err(state
                .error
                .unwrap_or_else(|| "el índice de Geofabrik no está disponible".to_string()));
        }
        if self
            .lock()
            .catalog
            .as_ref()
            .is_none_or(|catalog| catalog.get(id).is_none())
        {
            return Err(format!(
                "la región '{id}' no existe en el índice de Geofabrik"
            ));
        }
        let (fresh, position) = {
            let mut inner = self.lock();
            let fresh = inner.queue.enqueue(id);
            let position = inner
                .queue
                .active
                .as_ref()
                .filter(|active| *active == id)
                .map(|_| 0)
                .unwrap_or_else(|| {
                    // The transfer in flight is ahead of every waiting region.
                    let ahead = usize::from(inner.queue.active.is_some());
                    inner
                        .queue
                        .pending
                        .iter()
                        .position(|queued| queued == id)
                        .map(|index| ahead + index + 1)
                        .unwrap_or(0)
                });
            (fresh, position)
        };
        self.ensure_worker();
        Ok((!fresh, position))
    }

    fn ensure_worker(self: &Arc<Self>) {
        let mut inner = self.lock();
        if inner.worker.is_some() {
            return;
        }
        if inner.queue.active.is_none() && inner.queue.pending.is_empty() {
            return;
        }
        let Some(hub) = inner.self_ref.upgrade() else {
            return;
        };
        inner.worker = Some(std::thread::spawn(move || run_downloads(hub)));
    }

    fn set_progress(&self, id: &str, progress: DownloadProgress) {
        let mut inner = self.lock();
        if inner.queue.active.as_deref() == Some(id) {
            inner.progress = Some(progress);
        }
    }

    fn perform_download(&self, id: &str) {
        let store = self.store();
        let previous = store.read_state(id);
        let region = self
            .lock()
            .catalog
            .as_ref()
            .and_then(|catalog| catalog.get(id).cloned());
        let Some(region) = region else {
            // Without a catalog entry there is nothing to download, and leaving the state saying
            // "downloading" made the region look busy for ever.
            tracing::warn!("región '{id}' ausente del catálogo al empezar la descarga");
            let mut failed = RegionState::downloading(id);
            failed.status = RegionStatus::Error;
            failed.error = Some("la región no está en el índice de Geofabrik".to_string());
            let _ = store.write_state(&failed);
            return;
        };
        let progress_hub = self.lock().self_ref.upgrade();
        let progress_id = id.to_string();
        let progress: Arc<dyn Fn(DownloadProgress) + Send + Sync> = Arc::new(move |update| {
            if let Some(hub) = progress_hub.as_ref() {
                hub.set_progress(&progress_id, update);
            }
        });
        let cancel = self.lock().queue.cancel_flag();
        let mut downloader = RegionDownloader::new(store.clone(), Arc::clone(&self.transport))
            .with_progress(progress);
        if let Some(flag) = cancel.clone() {
            downloader = downloader.with_cancel(flag);
        }
        match downloader.download_and_chunk(&region) {
            Ok(state) => self.log_region_notes(id, &state.warnings),
            Err(error) => {
                // A cancelled transfer (the user removed the region) leaves nothing behind: not
                // the partial file, not the state, not the folder.
                if cancel.is_some_and(|flag| flag.load(Ordering::Relaxed)) {
                    let _ = store.remove(id);
                    tracing::info!("descarga de la región '{id}' cancelada");
                    return;
                }
                // A failed update must not throw away an extract that still works offline.
                if let Some(mut restored) = previous.filter(RegionState::is_ready) {
                    restored.error = Some(format!("la actualización falló: {error}"));
                    let _ = store.write_state(&restored);
                }
                tracing::warn!("la descarga de la región '{id}' falló: {error}");
            }
        }
    }

    /// Writes what a download had to say without stopping it (an extract with no `.md5`) to the
    /// activity log.
    fn log_region_notes(&self, id: &str, warnings: &[String]) {
        if warnings.is_empty() {
            return;
        }
        let time = terracorsa_pipeline::journal::now_stamp().1;
        let entries: Vec<terracorsa_pipeline::LogEntry> = warnings
            .iter()
            .map(|message| terracorsa_pipeline::LogEntry {
                time: time.clone(),
                stage: "Región".to_string(),
                source: id.to_string(),
                message: message.clone(),
                duration_ms: None,
            })
            .collect();
        for entry in &entries {
            tracing::warn!("{}", entry.message);
        }
        let _ = crate::persist_activity_log(&self.config_dir, &entries);
    }

    /// Stops the download of `id`, whether it is in flight or still waiting, and returns whether
    /// there was something to stop.
    pub fn cancel_download(&self, id: &str) -> bool {
        self.lock().queue.cancel(id)
    }

    /// Deletes a downloaded region and returns the bytes freed. A download in flight or queued for
    /// it is cancelled first: "Quitar" leaves nothing behind instead of refusing.
    pub fn remove_region(&self, id: &str) -> Result<u64, String> {
        self.cancel_download(id);
        self.store().remove(id).map_err(|error| error.to_string())
    }

    /// Region that covers `bbox`, whether it is downloaded, and the date of its data.
    pub fn which(&self, bbox: &BoundingBox) -> Value {
        let catalog_state = self.ensure_catalog_cached();
        let store = self.store();
        let installed = store.regions_covering(bbox);

        let catalog_suggestions: Vec<(String, String, Option<u64>)> = {
            let inner = self.lock();
            inner
                .catalog
                .as_ref()
                .map(|catalog| {
                    catalog
                        .regions_for_bbox(bbox)
                        .into_iter()
                        .map(|region| {
                            (
                                region.id.clone(),
                                region.name.clone(),
                                catalog.size_bytes(&region.id),
                            )
                        })
                        .collect()
                })
                .unwrap_or_default()
        };

        let mut regions: Vec<Value> = Vec::new();
        if catalog_suggestions.is_empty() {
            for (meta, state) in &installed {
                let size = std::fs::metadata(store.pbf_path(&meta.id))
                    .ok()
                    .map(|meta| meta.len())
                    .or(state.size_bytes);
                regions.push(json!({
                    "id": meta.id,
                    "name": meta.name,
                    "size_bytes": size,
                    "installed": true,
                }));
            }
        } else {
            for (id, name, size) in &catalog_suggestions {
                let installed_here = installed
                    .iter()
                    .any(|(meta, _)| &meta.id == id || meta.geometry.contains_bbox(bbox));
                let size = size.or_else(|| {
                    std::fs::metadata(store.pbf_path(id))
                        .ok()
                        .map(|meta| meta.len())
                });
                regions.push(json!({
                    "id": id,
                    "name": name,
                    "size_bytes": size,
                    "installed": installed_here,
                }));
            }
        }

        let covered = !regions.is_empty()
            && regions
                .iter()
                .all(|region| region.get("installed").and_then(Value::as_bool) == Some(true));
        let data_date = installed
            .iter()
            .filter_map(|(_, state)| state.data_date.clone())
            .max();
        let first = regions.first().cloned().unwrap_or(Value::Null);

        json!({
            "covered": covered,
            "installed": covered,
            "region": first,
            "regions": regions,
            "data_date": data_date,
            "index_available": catalog_state.available,
        })
    }

    /// Suggestions for a box no downloaded region covers (cached catalog only, never the network).
    ///
    /// A box that crosses a regional frontier returns one entry per leaf region it touches, so the
    /// interface can offer both instead of the whole country.
    pub fn suggestions_for_bbox(&self, bbox: &BoundingBox) -> Vec<RegionSuggestion> {
        self.ensure_catalog_cached();
        let inner = self.lock();
        let Some(catalog) = inner.catalog.as_ref() else {
            return Vec::new();
        };
        catalog
            .regions_for_bbox(bbox)
            .into_iter()
            .map(|region| RegionSuggestion::new(region, catalog.size_bytes(&region.id)))
            .collect()
    }

    /// First suggestion for a box (kept for callers that still want a single answer).
    pub fn suggestion_for_bbox(&self, bbox: &BoundingBox) -> Option<RegionSuggestion> {
        self.suggestions_for_bbox(bbox).into_iter().next()
    }

    /// Bytes and file counts of each cache part.
    pub fn cache_usage(&self) -> Value {
        let mut parts = Vec::new();
        let mut total = 0_u64;
        for (part, label) in CACHE_PARTS {
            let (files, bytes) = cache_part_usage(&self.cache_dir, part);
            total += bytes;
            parts.push(json!({
                "part": part,
                "label": label,
                "bytes": bytes,
                "bytes_human": human_bytes(bytes),
                "files": files,
            }));
        }
        json!({
            "cache_dir": self.cache_dir.display().to_string(),
            "parts": parts,
            "total_bytes": total,
            "total_human": human_bytes(total),
        })
    }

    /// Empties one cache part and returns the bytes released.
    pub fn clear_cache(&self, part: &str) -> Result<u64, String> {
        if !CACHE_PARTS.iter().any(|(name, _)| *name == part) {
            return Err(format!("parte de caché desconocida: '{part}'"));
        }
        if part == "regions" && self.lock().queue.holds_any() {
            return Err(
                "hay una descarga de región en curso; espera a que termine antes de vaciar"
                    .to_string(),
            );
        }
        if part == "textures" && crate::textures::global_is_downloading() {
            return Err(
                "hay una descarga de texturas en curso; espera a que termine antes de vaciar"
                    .to_string(),
            );
        }
        cache_clear_part(&self.cache_dir, part)
    }

    /// Prunes transient cache files (`ortho_`, `elev_`, then `osm_`) by oldest modification time
    /// if a `cache_limit_mb` is configured and exceeded. Never removes downloaded `regions/` or
    /// `textures/`.
    pub fn prune_if_needed(&self) -> PruneReport {
        let Some(limit_mb) = self.settings().cache_limit_mb else {
            return PruneReport::default();
        };
        let _guard = self
            .prune_lock
            .lock()
            .unwrap_or_else(|error| error.into_inner());
        let limit_bytes = limit_mb.saturating_mul(BYTES_PER_MB);
        prune_cache_to_limit(&self.cache_dir, limit_bytes)
    }

    /// Regions whose data is older than the chosen period, recording that the check ran.
    pub fn queue_due_updates(self: &Arc<Self>, now_unix: u64) -> Vec<String> {
        let settings = self.settings();
        if !should_check_updates(settings.last_update_check_unix, now_unix) {
            return Vec::new();
        }
        let due: Vec<String> = self
            .store()
            .ready_regions()
            .into_iter()
            .filter(|(_, state)| {
                should_refresh(
                    state.data_date.as_deref(),
                    settings.update_period,
                    settings.last_update_check_unix,
                    now_unix,
                )
            })
            .map(|(meta, _)| meta.id)
            .collect();
        let mut checked = settings;
        checked.last_update_check_unix = Some(now_unix);
        let _ = self.save_settings(&checked);
        for id in &due {
            if let Err(error) = self.enqueue_download(id) {
                tracing::warn!("no se pudo encolar la actualización de '{id}': {error}");
            }
        }
        due
    }

    /// Kicks the daily update check on a background thread so startup never waits for the network.
    pub fn spawn_startup_update_check(self: &Arc<Self>) {
        let hub = Arc::clone(self);
        std::thread::spawn(move || {
            let now = unix_now();
            let due = hub.queue_due_updates(now);
            if !due.is_empty() {
                tracing::info!("regiones que se vuelven a descargar: {}", due.join(", "));
            }
        });
    }

    /// Waits until the download worker has no region left (used by the tests).
    pub fn wait_for_idle(&self) {
        loop {
            let handle = self.lock().worker.take();
            match handle {
                Some(handle) => {
                    let _ = handle.join();
                }
                None => return,
            }
        }
    }
}

fn status_wire(status: RegionStatus) -> &'static str {
    match status {
        RegionStatus::Downloading => "downloading",
        RegionStatus::Chunking => "chunking",
        RegionStatus::Ready => "ready",
        RegionStatus::Error => "error",
    }
}

/// The one status the interface shows for a region: nothing installed, downloading, rebuilding its
/// cells, ready, failed, or ready but built with an older chunk filter.
fn region_state(state: Option<&RegionState>, chunking: bool) -> &'static str {
    let Some(state) = state else {
        return "none";
    };
    match state.status {
        RegionStatus::Downloading => "downloading",
        RegionStatus::Chunking => "chunking",
        RegionStatus::Error => "error",
        RegionStatus::Ready if chunking => "chunking",
        RegionStatus::Ready if state.is_chunk_filter_stale() => "stale",
        RegionStatus::Ready => "ready",
    }
}

fn run_downloads(hub: Arc<RegionsHub>) {
    loop {
        let next = {
            let mut inner = hub.lock();
            let next = inner.queue.start_next();
            if next.is_some() {
                inner.progress = None;
            }
            next
        };
        let Some(id) = next else {
            let mut inner = hub.lock();
            inner.worker = None;
            inner.progress = None;
            return;
        };
        hub.perform_download(&id);
        hub.lock().queue.finish();
    }
}

/// `<config>/terracorsa`, honouring `TERRACORSA_CONFIG_DIR` like the cache honours its own env var.
fn default_config_dir() -> PathBuf {
    if let Some(dir) = std::env::var_os("TERRACORSA_CONFIG_DIR") {
        if !dir.is_empty() {
            return PathBuf::from(dir);
        }
    }
    dirs::config_dir()
        .map(|base| base.join("terracorsa"))
        .unwrap_or_else(|| std::env::temp_dir().join("terracorsa_config"))
}

fn resolve_effective_cache_dir(config_dir: &Path) -> PathBuf {
    if let Ok(env_dir) = std::env::var("TERRACORSA_CACHE_DIR") {
        let trimmed = env_dir.trim();
        if !trimmed.is_empty() {
            return PathBuf::from(trimmed);
        }
    }
    if let Some(custom) = std::fs::read_to_string(config_dir.join("settings.json"))
        .ok()
        .and_then(|raw| serde_json::from_str::<Settings>(&raw).ok())
        .and_then(|settings| settings.cache_dir)
    {
        let trimmed = custom.trim();
        if !trimmed.is_empty() {
            let candidate = Path::new(trimmed);
            if candidate.is_absolute() && candidate.is_dir() {
                return candidate.to_path_buf();
            }
        }
    }
    default_geo_cache_dir()
}

/// Validates that a user-chosen cache directory is absolute, exists as a directory, and is
/// writable using a probe file.
pub fn validate_writable_cache_dir(path: &Path) -> Result<PathBuf, String> {
    if !path.is_absolute() {
        return Err("la ruta de la caché debe ser absoluta".to_string());
    }
    if !path.is_dir() {
        return Err(format!(
            "la carpeta '{}' no existe o no es un directorio",
            path.display()
        ));
    }
    let probe = path.join(format!(
        ".terracorsa-write-probe-{}-{}",
        std::process::id(),
        unix_now()
    ));
    std::fs::write(&probe, b"ok").map_err(|error| {
        format!(
            "la carpeta '{}' no tiene permisos de escritura: {error}",
            path.display()
        )
    })?;
    let _ = std::fs::remove_file(&probe);
    Ok(path.to_path_buf())
}

/// Result of automatic cache pruning.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct PruneReport {
    pub deleted_files: usize,
    pub freed_bytes: u64,
}

/// Deletes the oldest transient cache files until total cache size is `<= limit_bytes`.
///
/// Deletion order: `ortho_` and `elev_` files sorted by oldest modification time first, then
/// `osm_` files by oldest modification time if still over the limit. Never touches `regions/` or
/// `textures/`.
pub fn prune_cache_to_limit(cache_dir: &Path, limit_bytes: u64) -> PruneReport {
    let mut total_bytes = CACHE_PARTS
        .iter()
        .map(|(part, _)| cache_part_usage(cache_dir, part).1)
        .sum::<u64>();
    if total_bytes <= limit_bytes {
        return PruneReport::default();
    }

    let Ok(entries) = std::fs::read_dir(cache_dir) else {
        return PruneReport::default();
    };

    #[derive(Clone)]
    struct Candidate {
        tier: u8,
        modified: SystemTime,
        size: u64,
        path: PathBuf,
    }

    let mut candidates = Vec::new();
    for entry in entries.flatten() {
        let name = entry.file_name();
        let Some(name) = name.to_str() else {
            continue;
        };
        let tier = if name.starts_with("ortho_") || name.starts_with("elev_") {
            0
        } else if name.starts_with("osm_") {
            1
        } else {
            continue;
        };
        let Ok(meta) = entry.metadata() else {
            continue;
        };
        if !meta.is_file() {
            continue;
        }
        let modified = meta.modified().unwrap_or(UNIX_EPOCH);
        candidates.push(Candidate {
            tier,
            modified,
            size: meta.len(),
            path: entry.path(),
        });
    }

    candidates.sort_by(|a, b| {
        a.tier
            .cmp(&b.tier)
            .then_with(|| a.modified.cmp(&b.modified))
            .then_with(|| a.path.cmp(&b.path))
    });

    let mut report = PruneReport::default();
    for candidate in candidates {
        if total_bytes <= limit_bytes {
            break;
        }
        if std::fs::remove_file(&candidate.path).is_ok() {
            report.deleted_files += 1;
            report.freed_bytes += candidate.size;
            total_bytes = total_bytes.saturating_sub(candidate.size);
        }
    }
    report
}

fn cache_part_usage(cache_dir: &Path, part: &str) -> (usize, u64) {
    if part == "regions" || part == "textures" {
        let dir = cache_dir.join(part);
        let files = count_files(&dir);
        return (files, directory_size(&dir));
    }
    let Some(prefix) = part_prefix(part) else {
        return (0, 0);
    };
    let Ok(entries) = std::fs::read_dir(cache_dir) else {
        return (0, 0);
    };
    let mut files = 0;
    let mut bytes = 0;
    for entry in entries.flatten() {
        let name = entry.file_name();
        let Some(name) = name.to_str() else {
            continue;
        };
        if !name.starts_with(prefix) {
            continue;
        }
        if let Ok(meta) = entry.metadata() {
            if meta.is_file() {
                files += 1;
                bytes += meta.len();
            }
        }
    }
    (files, bytes)
}

fn cache_clear_part(cache_dir: &Path, part: &str) -> Result<u64, String> {
    if part == "regions" || part == "textures" {
        let dir = cache_dir.join(part);
        let bytes = directory_size(&dir);
        if dir.is_dir() {
            std::fs::remove_dir_all(&dir)
                .map_err(|error| format!("no se pudo vaciar {}: {error}", dir.display()))?;
        }
        return Ok(bytes);
    }
    let prefix = part_prefix(part).ok_or_else(|| format!("parte de caché desconocida: '{part}'"))?;
    let entries = std::fs::read_dir(cache_dir)
        .map_err(|error| format!("no se pudo leer {}: {error}", cache_dir.display()))?;
    let mut freed = 0;
    for entry in entries.flatten() {
        let name = entry.file_name();
        let Some(name) = name.to_str() else {
            continue;
        };
        if !name.starts_with(prefix) {
            continue;
        }
        let path = entry.path();
        if !path.is_file() {
            continue;
        }
        let size = entry.metadata().map(|meta| meta.len()).unwrap_or(0);
        if std::fs::remove_file(&path).is_ok() {
            freed += size;
        }
    }
    Ok(freed)
}

fn part_prefix(part: &str) -> Option<&'static str> {
    match part {
        "elevation" => Some("elev_"),
        "ortho" => Some("ortho_"),
        "overpass" => Some("osm_"),
        _ => None,
    }
}

fn count_files(dir: &Path) -> usize {
    let Ok(entries) = std::fs::read_dir(dir) else {
        return 0;
    };
    entries
        .flatten()
        .map(|entry| match entry.metadata() {
            Ok(meta) if meta.is_dir() => count_files(&entry.path()),
            Ok(_) => 1,
            Err(_) => 0,
        })
        .sum()
}

fn directory_size(dir: &Path) -> u64 {
    let Ok(entries) = std::fs::read_dir(dir) else {
        return 0;
    };
    entries
        .flatten()
        .map(|entry| match entry.metadata() {
            Ok(meta) if meta.is_dir() => directory_size(&entry.path()),
            Ok(meta) => meta.len(),
            Err(_) => 0,
        })
        .sum()
}

/// Region endpoints served by the local HTTP server.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RegionsRoute {
    Catalog,
    Size,
    Status,
    Download,
    Remove,
    Which,
    SettingsGet,
    SettingsPost,
    CacheUsage,
    CacheClear,
    CachePrune,
    Rechunk,
    Cancel,
}

/// Maps a method and path to a region route, or `None` for unrelated requests.
pub fn route_for(method: &str, path: &str) -> Option<RegionsRoute> {
    match (method, path) {
        ("GET", "/api/regions/catalog") => Some(RegionsRoute::Catalog),
        ("POST", "/api/regions/size") => Some(RegionsRoute::Size),
        ("GET", "/api/regions/status") => Some(RegionsRoute::Status),
        ("POST", "/api/regions/download") => Some(RegionsRoute::Download),
        ("POST", "/api/regions/remove") => Some(RegionsRoute::Remove),
        ("GET", "/api/regions/which") => Some(RegionsRoute::Which),
        ("GET", "/api/settings") => Some(RegionsRoute::SettingsGet),
        ("POST", "/api/settings") => Some(RegionsRoute::SettingsPost),
        ("GET", "/api/cache/usage") => Some(RegionsRoute::CacheUsage),
        ("POST", "/api/cache/clear") => Some(RegionsRoute::CacheClear),
        ("POST", "/api/cache/prune") => Some(RegionsRoute::CachePrune),
        ("POST", "/api/regions/rechunk") => Some(RegionsRoute::Rechunk),
        ("POST", "/api/regions/cancel") => Some(RegionsRoute::Cancel),
        _ => None,
    }
}

/// Writes the response for a region route.
pub fn handle(
    stream: &mut TcpStream,
    hub: &Arc<RegionsHub>,
    route: RegionsRoute,
    req: &HttpRequest,
) -> io::Result<()> {
    let (status, body) = respond(hub, route, req);
    write_json_response(stream, status, &body)
}

/// Computes the status code and JSON body for a region route.
pub fn respond(hub: &Arc<RegionsHub>, route: RegionsRoute, req: &HttpRequest) -> (u16, Value) {
    match route {
        RegionsRoute::Catalog => (200, hub.catalog_view()),
        RegionsRoute::Status => (200, hub.status_view()),
        RegionsRoute::CacheUsage => (200, hub.cache_usage()),
        RegionsRoute::SettingsGet => (200, hub.settings_view()),
        RegionsRoute::SettingsPost => save_settings_response(hub, req),
        RegionsRoute::Size => {
            let id = match region_id_body(req) {
                Ok(id) => id,
                Err(error) => return error_response(400, "invalid_request", error),
            };
            match hub.region_size(&id) {
                Ok(bytes) => (
                    200,
                    json!({ "id": id, "size_bytes": bytes, "size_human": bytes.map(human_bytes) }),
                ),
                Err(error) => error_response(404, "region_size_unavailable", error),
            }
        }
        RegionsRoute::Download => {
            let id = match region_id_body(req) {
                Ok(id) => id,
                Err(error) => return error_response(400, "invalid_request", error),
            };
            match hub.enqueue_download(&id) {
                Ok((already, position)) => (
                    200,
                    json!({ "ok": true, "id": id, "queued": true, "already": already, "position": position }),
                ),
                Err(error) => error_response(409, "download_rejected", error),
            }
        }
        RegionsRoute::Remove => {
            let id = match region_id_body(req) {
                Ok(id) => id,
                Err(error) => return error_response(400, "invalid_request", error),
            };
            if !hub.store().region_dir(&id).is_dir() {
                return error_response(404, "region_not_installed", format!("la región '{id}' no está descargada"));
            }
            match hub.remove_region(&id) {
                Ok(freed) => (
                    200,
                    json!({ "ok": true, "id": id, "freed_bytes": freed, "freed_human": human_bytes(freed) }),
                ),
                Err(error) => error_response(409, "remove_rejected", error),
            }
        }
        RegionsRoute::Which => match parse_bbox_query(&req.query) {
            Some(bbox) => (200, hub.which(&bbox)),
            None => error_response(
                400,
                "invalid_request",
                "falta el parámetro 'bbox' con lat1,lon1,lat2,lon2".to_string(),
            ),
        },
        RegionsRoute::CacheClear => {
            #[derive(Deserialize)]
            struct ClearRequest {
                part: String,
            }
            let parsed: ClearRequest = match serde_json::from_slice(&req.body) {
                Ok(parsed) => parsed,
                Err(error) => {
                    return error_response(400, "invalid_request", format!("JSON inválido: {error}"))
                }
            };
            match hub.clear_cache(&parsed.part) {
                Ok(freed) => (
                    200,
                    json!({ "ok": true, "part": parsed.part, "freed_bytes": freed, "usage": hub.cache_usage() }),
                ),
                Err(error) => error_response(409, "cache_clear_rejected", error),
            }
        }
        RegionsRoute::CachePrune => {
            let report = hub.prune_if_needed();
            (
                200,
                json!({
                    "ok": true,
                    "deleted_files": report.deleted_files,
                    "freed_bytes": report.freed_bytes,
                    "usage": hub.cache_usage(),
                }),
            )
        }
        RegionsRoute::Rechunk => {
            let id = match region_id_body(req) {
                Ok(id) => id,
                Err(error) => return error_response(400, "invalid_request", error),
            };
            match hub.rechunk_region_in_background(id.clone()) {
                // A second click on a region that is already rebuilding is not a new pass: the
                // cells are rebuilt once and the answer says it was already on its way.
                Ok(started) => (
                    202,
                    json!({
                        "ok": true,
                        "id": id,
                        "rechunking": true,
                        "started": started,
                        "message": if started { "" } else { "ya en marcha" },
                    }),
                ),
                Err(error) => error_response(409, "rechunk_rejected", error),
            }
        }
        RegionsRoute::Cancel => {
            let id = match region_id_body(req) {
                Ok(id) => id,
                Err(error) => return error_response(400, "invalid_request", error),
            };
            // The region folder goes away too, so the region ends up in `none` rather than in an
            // error the user did not cause.
            let cancelled = hub.cancel_download(&id);
            match hub.remove_region(&id) {
                Ok(freed) => (
                    200,
                    json!({
                        "ok": true,
                        "id": id,
                        "cancelled": cancelled,
                        "freed_bytes": freed,
                        "freed_human": human_bytes(freed),
                    }),
                ),
                Err(error) => error_response(409, "cancel_rejected", error),
            }
        }
    }
}

fn save_settings_response(hub: &Arc<RegionsHub>, req: &HttpRequest) -> (u16, Value) {
    #[derive(Deserialize)]
    struct SettingsPatch {
        #[serde(default)]
        update_period: Option<String>,
        #[serde(default)]
        when_uncovered: Option<String>,
        #[serde(default)]
        download_textures_on_start: Option<bool>,
        #[serde(default)]
        language: Option<Value>,
        #[serde(default)]
        cache_dir: Option<Value>,
        #[serde(default)]
        cache_limit_mb: Option<Value>,
        #[serde(default)]
        cache_ortho: Option<bool>,
        #[serde(default)]
        cache_elevation: Option<bool>,
        #[serde(default)]
        photo_resolution: Option<String>,
        #[serde(default)]
        tree_density: Option<String>,
        #[serde(default)]
        horizon_km: Option<u32>,
        #[serde(default)]
        profile: Option<String>,
        #[serde(default)]
        official_roads: Option<bool>,
        #[serde(default)]
        fill_catastro_buildings: Option<bool>,
        #[serde(default)]
        surface_core: Option<bool>,
        #[serde(default)]
        last_zone: Option<LastZone>,
    }
    let patch: SettingsPatch = match serde_json::from_slice(&req.body) {
        Ok(patch) => patch,
        Err(error) => {
            return error_response(400, "invalid_request", format!("JSON inválido: {error}"))
        }
    };
    let mut settings = hub.settings();
    if let Some(raw) = patch.update_period {
        match UpdatePeriod::parse_wire(&raw) {
            Some(period) => settings.update_period = period,
            None => {
                return error_response(
                    400,
                    "invalid_request",
                    format!("periodo de actualización desconocido: '{raw}'"),
                )
            }
        }
    }
    if let Some(raw) = patch.when_uncovered {
        match WhenUncovered::parse_wire(&raw) {
            Some(behavior) => settings.when_uncovered = behavior,
            None => {
                return error_response(
                    400,
                    "invalid_request",
                    format!("comportamiento desconocido: '{raw}'"),
                )
            }
        }
    }
    if let Some(enabled) = patch.download_textures_on_start {
        settings.download_textures_on_start = enabled;
    }
    if let Some(lang_val) = patch.language {
        match lang_val {
            Value::Null => settings.language = None,
            Value::String(raw) => {
                let code = raw.trim().to_ascii_lowercase();
                if code.is_empty() {
                    settings.language = None;
                } else if matches!(code.as_str(), "es" | "en") {
                    settings.language = Some(code);
                } else {
                    return error_response(
                        400,
                        "invalid_request",
                        format!("idioma desconocido: '{raw}'"),
                    );
                }
            }
            _ => {
                return error_response(
                    400,
                    "invalid_request",
                    "el campo 'language' debe ser texto o null".to_string(),
                )
            }
        }
    }
    if let Some(dir_val) = patch.cache_dir {
        match dir_val {
            Value::Null => settings.cache_dir = None,
            Value::String(raw) => {
                let trimmed = raw.trim();
                if trimmed.is_empty() {
                    settings.cache_dir = None;
                } else {
                    match validate_writable_cache_dir(Path::new(trimmed)) {
                        Ok(valid) => settings.cache_dir = Some(valid.display().to_string()),
                        Err(reason) => return error_response(400, "invalid_cache_dir", reason),
                    }
                }
            }
            _ => {
                return error_response(
                    400,
                    "invalid_request",
                    "el campo 'cache_dir' debe ser una ruta de texto o null".to_string(),
                )
            }
        }
    }
    if let Some(limit_val) = patch.cache_limit_mb {
        match limit_val {
            Value::Null => settings.cache_limit_mb = None,
            Value::Number(num) => match num.as_u64() {
                Some(0) => settings.cache_limit_mb = None,
                Some(mb) => settings.cache_limit_mb = Some(mb),
                None => {
                    return error_response(
                        400,
                        "invalid_request",
                        "el límite de caché debe ser un entero positivo en MB o null".to_string(),
                    )
                }
            },
            _ => {
                return error_response(
                    400,
                    "invalid_request",
                    "el campo 'cache_limit_mb' debe ser un número o null".to_string(),
                )
            }
        }
    }
    if let Some(enabled) = patch.cache_ortho {
        settings.cache_ortho = enabled;
    }
    if let Some(enabled) = patch.cache_elevation {
        settings.cache_elevation = enabled;
    }
    if let Some(raw) = patch.photo_resolution {
        match PhotoResolution::parse_wire(&raw) {
            Some(resolution) => settings.photo_resolution = resolution,
            None => {
                return error_response(
                    400,
                    "invalid_request",
                    format!("resolución de foto desconocida: '{raw}'"),
                )
            }
        }
    }
    if let Some(raw) = patch.tree_density {
        match TreeDensity::parse_wire(&raw) {
            Some(density) => settings.tree_density = density,
            None => {
                return error_response(
                    400,
                    "invalid_request",
                    format!("densidad de árboles desconocida: '{raw}'"),
                )
            }
        }
    }
    if let Some(km) = patch.horizon_km {
        if !matches!(km, 1 | 3 | 5 | 8 | 12) {
            return error_response(
                400,
                "invalid_request",
                format!("radio del horizonte inválido: {km} (valores válidos: 1, 3, 5, 8, 12)"),
            );
        }
        settings.horizon_km = km;
    }
    if let Some(raw) = patch.profile {
        match raw.parse::<ResourceProfile>() {
            Ok(profile) => settings.profile = profile,
            Err(_) => {
                return error_response(
                    400,
                    "invalid_request",
                    format!("perfil de recursos desconocido: '{raw}'"),
                )
            }
        }
    }
    if let Some(enabled) = patch.official_roads {
        settings.official_roads = enabled;
    }
    if let Some(enabled) = patch.fill_catastro_buildings {
        settings.fill_catastro_buildings = enabled;
    }
    if let Some(enabled) = patch.surface_core {
        settings.surface_core = enabled;
    }
    if let Some(zone) = patch.last_zone {
        if !zone.is_valid() {
            return error_response(
                400,
                "invalid_request",
                "la última zona guardada no tiene una caja válida".to_string(),
            );
        }
        settings.last_zone = Some(zone);
    }
    if let Err(error) = hub.save_settings(&settings) {
        return error_response(
            500,
            "settings_write_failed",
            format!("no se pudieron guardar los ajustes: {error}"),
        );
    }
    let _ = hub.prune_if_needed();
    (200, hub.settings_view())
}

fn region_id_body(req: &HttpRequest) -> Result<String, String> {
    #[derive(Deserialize)]
    struct IdRequest {
        id: String,
    }
    let parsed: IdRequest =
        serde_json::from_slice(&req.body).map_err(|error| format!("JSON inválido: {error}"))?;
    let id = parsed.id.trim().to_string();
    if id.is_empty() {
        return Err("falta el identificador de la región".to_string());
    }
    Ok(id)
}

fn parse_bbox_query(query: &str) -> Option<BoundingBox> {
    for pair in query.split('&') {
        let Some((key, value)) = pair.split_once('=') else {
            continue;
        };
        if key != "bbox" {
            continue;
        }
        let decoded = crate::percent_decode(value);
        let numbers: Vec<f64> = decoded
            .split(',')
            .filter_map(|part| part.trim().parse::<f64>().ok())
            .collect();
        if numbers.len() != 4 {
            return None;
        }
        return BoundingBox::new(numbers[0], numbers[1], numbers[2], numbers[3]).ok();
    }
    None
}

/// Structured body the interface turns into the "download this region?" dialog.
///
/// The area's region comes from the pipeline when it knew one; otherwise the cached catalog is
/// asked, so an offline first run still names the extract the user has to download.
pub fn no_osm_data_body(
    hub: &RegionsHub,
    bbox: Option<[f64; 4]>,
    suggestion: Option<RegionSuggestion>,
) -> Value {
    let suggestions = bbox
        .and_then(|[min_lat, min_lon, max_lat, max_lon]| {
            BoundingBox::new(min_lat, min_lon, max_lat, max_lon)
                .ok()
                .map(|bbox| hub.suggestions_for_bbox(&bbox))
        })
        .filter(|suggestions| !suggestions.is_empty())
        .unwrap_or_else(|| suggestion.into_iter().collect());
    if suggestions.is_empty() {
        return json!({
            "error": "no_osm_data",
            "message": "No hay datos de OSM para esta zona y ninguna región descargada la cubre. \
                        Abre Ajustes y descarga la región que la contiene en «Regiones sin conexión».",
            "region": null,
            "regions": [],
        });
    }
    let names = suggestions
        .iter()
        .map(|suggestion| match suggestion.human_size() {
            Some(size) => format!("{} ({size})", suggestion.name),
            None => suggestion.name.clone(),
        })
        .collect::<Vec<_>>()
        .join(" + ");
    let message = if suggestions.len() == 1 {
        format!(
            "No hay datos de OSM para esta zona. Está en {names}: descárgala con \
             `terracorsa regions download {}`",
            suggestions[0].id
        )
    } else {
        format!(
            "No hay datos de OSM para esta zona. Está entre {} regiones ({names}): descárgalas \
             para generarla sin conexión",
            suggestions.len()
        )
    };
    let regions: Vec<Value> = suggestions
        .iter()
        .map(|suggestion| {
            json!({
                "id": suggestion.id,
                "name": suggestion.name,
                "size_bytes": suggestion.size_bytes,
            })
        })
        .collect();
    let first = regions[0].clone();
    json!({
        "error": "no_osm_data",
        "message": message,
        "region": first,
        "regions": regions,
    })
}

/// Structured body the interface turns into the "generate flat anyway?" dialog when no
/// elevation provider could serve the DEM and the request did not accept a flat track.
pub fn no_elevation_data_body(provider: String, reason: String) -> Value {
    let message = GeoError::NoElevationData {
        provider: provider.clone(),
        reason: reason.clone(),
    }
    .to_string();
    json!({
        "error": "no_elevation_data",
        "message": message,
        "provider": provider,
        "reason": reason,
    })
}

fn error_response(status: u16, code: &str, message: String) -> (u16, Value) {
    (status, json!({ "error": code, "message": message }))
}

fn global_hub() -> &'static Arc<RegionsHub> {
    static HUB: OnceLock<Arc<RegionsHub>> = OnceLock::new();
    HUB.get_or_init(RegionsHub::open_default)
}

/// Process-wide hub used by the local HTTP server.
pub fn global() -> &'static Arc<RegionsHub> {
    global_hub()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::http::HttpRequest;
    use std::collections::HashMap;
    use terracorsa_core_geo::providers::http::{DownloadedFile, HttpResponse, MockHttpTransport};

    const INDEX: &str = r#"{
        "type": "FeatureCollection",
        "features": [
            {
                "type": "Feature",
                "properties": {
                    "id": "spain",
                    "name": "Spain",
                    "urls": { "pbf": "https://example.org/spain-latest.osm.pbf" }
                },
                "geometry": { "type": "Polygon", "coordinates": [[[-9.5, 36.0], [4.5, 36.0], [4.5, 43.8], [-9.5, 43.8], [-9.5, 36.0]]] }
            },
            {
                "type": "Feature",
                "properties": {
                    "id": "la-rioja",
                    "parent": "spain",
                    "name": "La Rioja",
                    "urls": { "pbf": "https://example.org/la-rioja-latest.osm.pbf" }
                },
                "geometry": { "type": "Polygon", "coordinates": [[[-3.05, 41.9], [-1.6, 41.9], [-1.6, 42.6], [-3.05, 42.6], [-3.05, 41.9]]] }
            }
        ]
    }"#;

    const MULTI_INDEX: &str = r#"{
        "type": "FeatureCollection",
        "features": [
            {
                "type": "Feature",
                "properties": {
                    "id": "spain",
                    "name": "Spain",
                    "urls": { "pbf": "https://example.org/spain-latest.osm.pbf" }
                },
                "geometry": { "type": "Polygon", "coordinates": [[[-9.5, 36.0], [4.5, 36.0], [4.5, 43.8], [-9.5, 43.8], [-9.5, 36.0]]] }
            },
            {
                "type": "Feature",
                "properties": {
                    "id": "west",
                    "parent": "spain",
                    "name": "West",
                    "urls": { "pbf": "https://example.org/west-latest.osm.pbf" }
                },
                "geometry": { "type": "Polygon", "coordinates": [[[-9.5, 36.0], [-3.0, 36.0], [-3.0, 43.8], [-9.5, 43.8], [-9.5, 36.0]]] }
            },
            {
                "type": "Feature",
                "properties": {
                    "id": "east",
                    "parent": "spain",
                    "name": "East",
                    "urls": { "pbf": "https://example.org/east-latest.osm.pbf" }
                },
                "geometry": { "type": "Polygon", "coordinates": [[[-3.0, 36.0], [4.5, 36.0], [4.5, 43.8], [-3.0, 43.8], [-3.0, 36.0]]] }
            }
        ]
    }"#;

    struct TestHub {
        dir: tempfile::TempDir,
        hub: Arc<RegionsHub>,
        transport: Arc<MockHttpTransport>,
    }

    impl TestHub {
        fn new() -> Self {
            Self::with_transport(Arc::new(MockHttpTransport::new()))
        }

        fn with_index(index: &str) -> Self {
            Self::with_index_and_transport(index, Arc::new(MockHttpTransport::new()))
        }

        fn with_transport(transport: Arc<MockHttpTransport>) -> Self {
            Self::with_index_and_transport(INDEX, transport)
        }

        fn with_index_and_transport(index: &str, transport: Arc<MockHttpTransport>) -> Self {
            let dir = tempfile::tempdir().unwrap();
            let cache = dir.path().join("cache");
            std::fs::create_dir_all(cache.join("regions")).unwrap();
            std::fs::write(cache.join("regions/index-v1.json"), index).unwrap();
            let hub = RegionsHub::new(cache, dir.path().join("config"), transport.clone());
            Self {
                dir,
                hub,
                transport,
            }
        }

        fn cache_dir(&self) -> PathBuf {
            self.dir.path().join("cache")
        }

        fn get(&self, path: &str) -> (u16, Value) {
            self.call("GET", path, "")
        }

        fn post(&self, path: &str, body: Value) -> (u16, Value) {
            self.call("POST", path, &body.to_string())
        }

        fn call(&self, method: &str, path: &str, body: &str) -> (u16, Value) {
            let (route_path, query) = match path.split_once('?') {
                Some((path, query)) => (path, query.to_string()),
                None => (path, String::new()),
            };
            let route = route_for(method, route_path).expect("route must exist");
            let req = HttpRequest {
                method: method.to_string(),
                path: route_path.to_string(),
                query,
                headers: HashMap::new(),
                body: body.as_bytes().to_vec(),
            };
            respond(&self.hub, route, &req)
        }
    }

    #[test]
    fn routes_cover_every_region_endpoint_and_nothing_else() {
        for (method, path) in [
            ("GET", "/api/regions/catalog"),
            ("POST", "/api/regions/size"),
            ("GET", "/api/regions/status"),
            ("POST", "/api/regions/download"),
            ("POST", "/api/regions/remove"),
            ("GET", "/api/regions/which"),
            ("GET", "/api/settings"),
            ("POST", "/api/settings"),
            ("GET", "/api/cache/usage"),
            ("POST", "/api/cache/clear"),
            ("POST", "/api/regions/rechunk"),
            ("POST", "/api/regions/cancel"),
        ] {
            assert!(route_for(method, path).is_some(), "{method} {path} must route");
        }
        assert!(route_for("GET", "/api/build").is_none());
        assert!(route_for("POST", "/api/regions/catalog").is_none());
    }

    #[test]
    fn settings_default_when_missing_and_are_persisted_for_the_next_start() {
        let test = TestHub::new();
        let (status, body) = test.get("/api/settings");
        assert_eq!(status, 200);
        assert_eq!(body["update_period"], "monthly");
        assert_eq!(body["when_uncovered"], "ask");
        assert_eq!(body["download_textures_on_start"], true);

        let (status, body) = test.post(
            "/api/settings",
            json!({ "update_period": "weekly", "when_uncovered": "auto_download", "download_textures_on_start": false }),
        );
        assert_eq!(status, 200, "{body}");
        assert_eq!(body["update_period"], "weekly");
        assert_eq!(body["when_uncovered"], "auto_download");
        assert_eq!(body["download_textures_on_start"], false);

        let settings_file = test.dir.path().join("config/settings.json");
        assert!(settings_file.is_file(), "settings.json must be written");
        let reloaded = RegionsHub::new(
            test.cache_dir(),
            test.dir.path().join("config"),
            test.transport.clone(),
        );
        assert_eq!(reloaded.settings().update_period, UpdatePeriod::Weekly);
        assert_eq!(reloaded.settings().when_uncovered, WhenUncovered::AutoDownload);
        assert!(!reloaded.settings().download_textures_on_start);

        let (status, body) = test.post("/api/settings", json!({ "update_period": "hourly" }));
        assert_eq!(status, 400, "{body}");
        assert_eq!(body["error"], "invalid_request");
    }

    #[test]
    fn last_zone_is_saved_and_restored_on_the_next_start() {
        let test = TestHub::new();
        let zone = json!({
            "preset": "custom",
            "name": "zona_40_90_m3_70",
            "bbox": [40.89, -3.71, 40.91, -3.69],
            "points": [[40.895, -3.705], [40.905, -3.695]]
        });
        let (status, body) = test.post("/api/settings", json!({ "last_zone": zone }));
        assert_eq!(status, 200, "{body}");
        assert_eq!(body["last_zone"]["bbox"], json!([40.89, -3.71, 40.91, -3.69]));

        let reloaded = RegionsHub::new(
            test.cache_dir(),
            test.dir.path().join("config"),
            test.transport.clone(),
        );
        let saved = reloaded.settings().last_zone.expect("last zone");
        assert_eq!(saved.name, "zona_40_90_m3_70");
        assert_eq!(saved.bbox, [40.89, -3.71, 40.91, -3.69]);
        assert_eq!(saved.points.len(), 2);

        let (status, body) = test.post(
            "/api/settings",
            json!({ "last_zone": { "bbox": [40.99, -3.7, 40.90, -3.6] } }),
        );
        assert_eq!(status, 400, "{body}");
        assert_eq!(body["error"], "invalid_request");
    }

    #[test]
    fn catalog_endpoint_lists_the_tree_with_local_state_from_the_cached_index() {
        let test = TestHub::new();
        let store = test.hub.store();
        let region = {
            let mut catalog = RegionCatalog::new(test.cache_dir());
            catalog.load().unwrap();
            catalog.get("la-rioja").cloned().unwrap()
        };
        store.write_region_meta(&region).unwrap();
        let mut state = RegionState::downloading("la-rioja");
        state.status = RegionStatus::Ready;
        state.data_date = Some("2026-09-03".to_string());
        store.write_state(&state).unwrap();

        let (status, body) = test.get("/api/regions/catalog");
        assert_eq!(status, 200, "{body}");
        assert_eq!(body["available"], true);
        assert_eq!(body["count"], 2);
        let regions = body["regions"].as_array().unwrap();
        let rioja = regions
            .iter()
            .find(|region| region["id"] == "la-rioja")
            .expect("la-rioja must be listed");
        assert_eq!(rioja["name"], "La Rioja");
        assert_eq!(rioja["parent"], "spain");
        assert_eq!(rioja["status"], "ready");
        assert_eq!(rioja["data_date"], "2026-09-03");
        let spain = regions
            .iter()
            .find(|region| region["id"] == "spain")
            .unwrap();
        assert_eq!(spain["parent"], Value::Null);
        assert_eq!(spain["status"], Value::Null);
    }

    #[test]
    fn size_endpoint_caches_the_head_content_length_and_asks_only_once() {
        let test = TestHub::new();
        test.transport.push_response_with_headers(
            "https://example.org/la-rioja-latest.osm.pbf",
            200,
            Vec::new(),
            &[("content-length", "13900000")],
        );

        let (status, body) = test.post("/api/regions/size", json!({ "id": "la-rioja" }));
        assert_eq!(status, 200, "{body}");
        assert_eq!(body["size_bytes"], 13_900_000);
        assert_eq!(body["size_human"], "13,3 MB");

        let head_requests = test
            .transport
            .recorded_requests()
            .into_iter()
            .filter(|request| request.method == HttpMethod::Head)
            .count();
        assert_eq!(head_requests, 1, "the HEAD must be issued once");

        let (status, body) = test.post("/api/regions/size", json!({ "id": "la-rioja" }));
        assert_eq!(status, 200);
        assert_eq!(body["size_bytes"], 13_900_000);
        let head_requests = test
            .transport
            .recorded_requests()
            .into_iter()
            .filter(|request| request.method == HttpMethod::Head)
            .count();
        assert_eq!(head_requests, 1, "the cached size must not ask again");

        let sizes = std::fs::read_to_string(test.cache_dir().join("regions/sizes.json")).unwrap();
        assert!(sizes.contains("13900000"), "size cache must be on disk: {sizes}");

        let (status, body) = test.post("/api/regions/size", json!({ "id": "atlantida" }));
        assert_eq!(status, 404, "{body}");
    }

    /// Transport whose extract transfer blocks until the test releases it, so the queue can be
    /// observed while the first region is still downloading. It counts the transfers it runs at
    /// once and announces every start on a condition, so the test never has to look at the clock.
    struct GatedTransport {
        mock: MockHttpTransport,
        released: Mutex<bool>,
        gate: std::sync::Condvar,
        attempts: Mutex<Vec<String>>,
        /// Transfers that have started so far; the queue observations wait on this.
        started: Mutex<usize>,
        started_signal: std::sync::Condvar,
        in_flight: std::sync::atomic::AtomicUsize,
        max_in_flight: std::sync::atomic::AtomicUsize,
    }

    impl GatedTransport {
        fn new() -> Arc<Self> {
            Arc::new(Self {
                mock: MockHttpTransport::new(),
                released: Mutex::new(false),
                gate: std::sync::Condvar::new(),
                attempts: Mutex::new(Vec::new()),
                started: Mutex::new(0),
                started_signal: std::sync::Condvar::new(),
                in_flight: std::sync::atomic::AtomicUsize::new(0),
                max_in_flight: std::sync::atomic::AtomicUsize::new(0),
            })
        }

        fn release(&self) {
            *self.released.lock().unwrap() = true;
            self.gate.notify_all();
        }

        fn attempts(&self) -> Vec<String> {
            self.attempts.lock().unwrap().clone()
        }

        /// Blocks until the download worker has entered `count` transfers. Waiting for the
        /// condition —and not for a wall-clock deadline— is what keeps this independent of how
        /// loaded the machine is; the timeout is only a safety net so a broken queue fails
        /// instead of hanging the suite.
        fn wait_for_transfers(&self, count: usize, timeout: std::time::Duration) -> bool {
            let deadline = std::time::Instant::now() + timeout;
            let mut started = self.started.lock().unwrap();
            loop {
                if *started >= count {
                    return true;
                }
                let left = deadline.saturating_duration_since(std::time::Instant::now());
                if left.is_zero() {
                    return false;
                }
                let (guard, _) = self
                    .started_signal
                    .wait_timeout(started, left)
                    .unwrap();
                started = guard;
            }
        }

        /// Most transfers this transport ever had in flight at the same time.
        fn max_in_flight(&self) -> usize {
            self.max_in_flight
                .load(std::sync::atomic::Ordering::SeqCst)
        }
    }

    impl HttpTransport for GatedTransport {
        fn request(
            &self,
            method: HttpMethod,
            url: &str,
            body: Option<&[u8]>,
            headers: &[(&str, &str)],
        ) -> terracorsa_core_geo::Result<HttpResponse> {
            self.mock.request(method, url, body, headers)
        }

        fn download_to_file(
            &self,
            url: &str,
            dest: &Path,
            _resume_from: u64,
            _progress: &(dyn Fn(u64, Option<u64>) + Send + Sync),
        ) -> terracorsa_core_geo::Result<DownloadedFile> {
            let now = self
                .in_flight
                .fetch_add(1, std::sync::atomic::Ordering::SeqCst)
                + 1;
            self.max_in_flight
                .fetch_max(now, std::sync::atomic::Ordering::SeqCst);
            self.attempts.lock().unwrap().push(url.to_string());
            {
                let mut started = self.started.lock().unwrap();
                *started += 1;
                self.started_signal.notify_all();
            }
            let mut released = self.released.lock().unwrap();
            while !*released {
                released = self.gate.wait(released).unwrap();
            }
            drop(released);
            self.in_flight
                .fetch_sub(1, std::sync::atomic::Ordering::SeqCst);
            // A body that is not an OSM PBF fails at once, without the retry loop.
            std::fs::write(dest, b"<html>no</html>").unwrap();
            Ok(DownloadedFile {
                status: 200,
                bytes_written: 15,
                content_length: Some(15),
                final_url: url.to_string(),
                headers: Vec::new(),
            })
        }
    }

    #[test]
    fn enqueueing_the_same_region_twice_keeps_a_single_entry() {
        let mut queue = DownloadQueue::default();
        assert!(queue.enqueue("madrid"));
        assert!(
            !queue.enqueue("madrid"),
            "a second request must be reported as already queued"
        );
        assert_eq!(queue.queued_ids(), vec!["madrid".to_string()]);

        assert_eq!(queue.start_next().as_deref(), Some("madrid"));
        assert!(!queue.enqueue("madrid"), "the active region is already held");
        assert!(queue.queued_ids().is_empty());

        queue.finish();
        assert!(queue.enqueue("madrid"), "once finished it can be queued again");
    }

    #[test]
    fn download_endpoint_queues_one_transfer_at_a_time_and_remove_clears_the_queue() {
        let transport = GatedTransport::new();
        for region in ["la-rioja", "spain"] {
            transport.mock.push_response(
                format!("https://example.org/{region}-latest.osm.pbf.md5"),
                200,
                "d41d8cd98f00b204e9800998ecf8427e",
            );
        }
        let dir = tempfile::tempdir().unwrap();
        let cache = dir.path().join("cache");
        std::fs::create_dir_all(cache.join("regions")).unwrap();
        std::fs::write(cache.join("regions/index-v1.json"), INDEX).unwrap();
        let hub = RegionsHub::new(cache, dir.path().join("config"), transport.clone());

        let (status, body) = respond(
            &hub,
            RegionsRoute::Download,
            &HttpRequest {
                method: "POST".to_string(),
                path: "/api/regions/download".to_string(),
                query: String::new(),
                headers: HashMap::new(),
                body: br#"{"id":"la-rioja"}"#.to_vec(),
            },
        );
        assert_eq!(status, 200, "{body}");
        assert_eq!(body["queued"], true);
        assert_eq!(body["position"], 1);

        let (status, body) = respond(
            &hub,
            RegionsRoute::Download,
            &HttpRequest {
                method: "POST".to_string(),
                path: "/api/regions/download".to_string(),
                query: String::new(),
                headers: HashMap::new(),
                body: br#"{"id":"spain"}"#.to_vec(),
            },
        );
        assert_eq!(status, 200);
        assert_eq!(body["position"], 2, "spain must wait behind la-rioja");

        // Wait until the first transfer is really in flight, then look at the queue. The wait is
        // on the condition the transport raises, never on a wall-clock budget: on a loaded machine
        // the worker may take a while to get there, and that is not a broken queue.
        assert!(
            transport.wait_for_transfers(1, std::time::Duration::from_secs(120)),
            "the download never started"
        );
        let (status, body) = respond(
            &hub,
            RegionsRoute::Status,
            &HttpRequest {
                method: "GET".to_string(),
                path: "/api/regions/status".to_string(),
                query: String::new(),
                headers: HashMap::new(),
                body: Vec::new(),
            },
        );
        assert_eq!(status, 200);
        assert_eq!(body["active"]["id"], "la-rioja");
        assert_eq!(body["queued"], json!(["spain"]));

        // The transport counts the transfers it runs at once, so a second one cannot slip in
        // between two assertions: the invariant is the count, not what happens to be true after
        // a sleep.
        assert_eq!(
            transport.max_in_flight(),
            1,
            "only one extract transfer may be in flight"
        );

        transport.release();
        hub.wait_for_idle();
        assert_eq!(
            transport.max_in_flight(),
            1,
            "the two regions must be transferred one after the other"
        );
        assert_eq!(
            transport.attempts(),
            vec![
                "https://example.org/la-rioja-latest.osm.pbf".to_string(),
                "https://example.org/spain-latest.osm.pbf".to_string(),
            ],
            "the queue must transfer one region after the other"
        );
    }

    #[test]
    fn remove_endpoint_deletes_the_region_folder_and_reports_the_bytes_freed() {
        let test = TestHub::new();
        let store = test.hub.store();
        let mut region = {
            let mut catalog = RegionCatalog::new(test.cache_dir());
            catalog.load().unwrap();
            catalog.get("la-rioja").cloned().unwrap()
        };
        region.parent = Some("spain".to_string());
        store.write_region_meta(&region).unwrap();
        let mut state = RegionState::downloading("la-rioja");
        state.status = RegionStatus::Ready;
        store.write_state(&state).unwrap();
        assert!(store.region_dir("la-rioja").is_dir());

        let (status, body) = test.post("/api/regions/remove", json!({ "id": "la-rioja" }));
        assert_eq!(status, 200, "{body}");
        assert_eq!(body["ok"], true);
        assert!(body["freed_bytes"].as_u64().unwrap() > 0);
        assert!(!store.region_dir("la-rioja").exists());

        let (status, body) = test.post("/api/regions/remove", json!({ "id": "la-rioja" }));
        assert_eq!(status, 404, "{body}");
        assert_eq!(body["error"], "region_not_installed");
    }

    #[test]
    fn a_failed_region_shows_one_state_and_offers_no_rechunk() {
        let test = TestHub::new();
        let store = test.hub.store();
        let mut region = {
            let mut catalog = RegionCatalog::new(test.cache_dir());
            catalog.load().unwrap();
            catalog.get("la-rioja").cloned().unwrap()
        };
        region.parent = Some("spain".to_string());
        store.write_region_meta(&region).unwrap();
        // What a download that never got its extract looks like: error, no cells, no filter.
        let mut state = RegionState::downloading("la-rioja");
        state.status = RegionStatus::Error;
        state.error = Some("HTTP 404".to_string());
        store.write_state(&state).unwrap();

        let (status, body) = test.get("/api/regions/status");
        assert_eq!(status, 200, "{body}");
        let entry = body["regions"]
            .as_array()
            .and_then(|regions| regions.iter().find(|region| region["id"] == "la-rioja").cloned())
            .expect("the failed region is still listed");
        assert_eq!(
            entry["state"], "error",
            "one clear status, not error and stale at once: {entry}"
        );
        assert_eq!(
            entry["needs_rechunk"], false,
            "a region without an extract has nothing to re-chunk: {entry}"
        );
        assert_eq!(entry["cells"], 0);

        let (_, catalog) = test.get("/api/regions/catalog");
        let tree_entry = catalog["regions"]
            .as_array()
            .and_then(|regions| regions.iter().find(|region| region["id"] == "la-rioja").cloned())
            .expect("the region is in the tree");
        assert_eq!(
            tree_entry["state"], "error",
            "the tree says the same as the card: {tree_entry}"
        );
    }

    #[test]
    fn removing_a_region_that_is_downloading_cancels_it_and_leaves_nothing() {
        let test = TestHub::new();
        let store = test.hub.store();
        let mut region = {
            let mut catalog = RegionCatalog::new(test.cache_dir());
            catalog.load().unwrap();
            catalog.get("la-rioja").cloned().unwrap()
        };
        region.parent = Some("spain".to_string());
        store.write_region_meta(&region).unwrap();
        let state = RegionState::downloading("la-rioja");
        store.write_state(&state).unwrap();

        // The transfer is in flight: the queue holds it and gave it its stop flag.
        let flag = {
            let mut inner = test.hub.lock();
            inner.queue.enqueue("la-rioja");
            assert_eq!(inner.queue.start_next().as_deref(), Some("la-rioja"));
            inner.queue.cancel_flag().expect("a flag for the transfer")
        };
        assert!(!flag.load(Ordering::Relaxed));

        let (status, body) = test.post("/api/regions/remove", json!({ "id": "la-rioja" }));
        assert_eq!(status, 200, "{body}");
        assert!(
            flag.load(Ordering::Relaxed),
            "the transfer has to be asked to stop"
        );
        assert!(
            !store.region_dir("la-rioja").exists(),
            "Quitar has to take the folder away, extract and state included"
        );
        assert!(
            !test
                .hub
                .lock()
                .queue
                .pending
                .iter()
                .any(|queued| queued == "la-rioja"),
            "a removed region cannot linger in the waiting list"
        );

        let (_, status_view) = test.get("/api/regions/status");
        assert!(
            status_view["regions"]
                .as_array()
                .is_none_or(|regions| regions.iter().all(|region| region["id"] != "la-rioja")),
            "a removed region is in `none`, it is not listed: {status_view}"
        );
    }

    #[test]
    fn the_cancel_route_stops_the_transfer_and_answers_what_it_did() {
        let test = TestHub::new();
        let store = test.hub.store();
        let mut region = {
            let mut catalog = RegionCatalog::new(test.cache_dir());
            catalog.load().unwrap();
            catalog.get("la-rioja").cloned().unwrap()
        };
        region.parent = Some("spain".to_string());
        store.write_region_meta(&region).unwrap();
        store
            .write_state(&RegionState::downloading("la-rioja"))
            .unwrap();

        let flag = {
            let mut inner = test.hub.lock();
            inner.queue.enqueue("la-rioja");
            inner.queue.start_next();
            inner.queue.cancel_flag().expect("a flag for the transfer")
        };

        let (status, body) = test.post("/api/regions/cancel", json!({ "id": "la-rioja" }));
        assert_eq!(status, 200, "{body}");
        assert_eq!(body["cancelled"], true);
        assert!(flag.load(Ordering::Relaxed), "the flag stops the loop");
        assert!(
            !store.region_dir("la-rioja").exists(),
            "a cancelled download leaves no partial and no region folder"
        );

        let (_, status_view) = test.get("/api/regions/status");
        assert!(
            status_view["regions"]
                .as_array()
                .is_none_or(|regions| regions.iter().all(|region| region["id"] != "la-rioja")),
            "the region ends up in `none`: {status_view}"
        );
    }

    #[test]
    fn which_suggests_the_two_leaves_when_the_box_crosses_their_frontier() {
        let test = TestHub::with_index(MULTI_INDEX);
        let (status, body) = test.get("/api/regions/which?bbox=40.0,-3.1,40.2,-2.9");
        assert_eq!(status, 200, "{body}");
        assert_eq!(body["covered"], false);
        assert_eq!(body["index_available"], true);
        let regions = body["regions"].as_array().expect("regions array");
        assert_eq!(
            regions
                .iter()
                .map(|region| region["id"].as_str().unwrap())
                .collect::<Vec<_>>(),
            vec!["west", "east"],
            "both leaf regions must be suggested: {body}"
        );
        assert_eq!(
            body["region"]["id"], "west",
            "the first one stays as `region`"
        );

        let no_data = no_osm_data_body(&test.hub, Some([40.0, -3.1, 40.2, -2.9]), None);
        assert_eq!(no_data["error"], "no_osm_data");
        assert_eq!(no_data["regions"].as_array().unwrap().len(), 2);
        let message = no_data["message"].as_str().unwrap();
        assert!(
            message.contains("East") && message.contains("West"),
            "{message}"
        );
    }

    #[test]
    fn which_reports_coverage_again_when_both_leaves_are_downloaded() {
        let test = TestHub::with_index(MULTI_INDEX);
        let store = test.hub.store();
        for id in ["east", "west"] {
            let mut catalog = RegionCatalog::new(test.cache_dir());
            catalog.load().unwrap();
            let region = catalog.get(id).cloned().unwrap();
            store.write_region_meta(&region).unwrap();
            std::fs::create_dir_all(store.cells_dir(id)).unwrap();
            std::fs::write(store.cells_dir(id).join("manifest.json"), "{}").unwrap();
            let mut state = RegionState::downloading(id);
            state.status = RegionStatus::Ready;
            state.data_date = Some("2026-09-03".to_string());
            store.write_state(&state).unwrap();
        }

        let (status, body) = test.get("/api/regions/which?bbox=40.0,-3.1,40.2,-2.9");
        assert_eq!(status, 200, "{body}");
        assert_eq!(body["covered"], true, "{body}");
        assert_eq!(body["regions"].as_array().unwrap().len(), 2);
        assert!(body["regions"]
            .as_array()
            .unwrap()
            .iter()
            .all(|region| region["installed"] == true));
    }

    #[test]
    fn which_reports_the_covering_region_only_when_it_is_downloaded() {
        let test = TestHub::new();
        let (status, body) = test.get("/api/regions/which?bbox=42.45,-2.46,42.47,-2.43");
        assert_eq!(status, 200, "{body}");
        assert_eq!(body["covered"], false);
        assert_eq!(body["region"]["id"], "la-rioja");
        assert_eq!(body["region"]["name"], "La Rioja");

        let (status, body) = test.get("/api/regions/which?bbox=0,0,0.01,0.01");
        assert_eq!(status, 200);
        assert_eq!(body["covered"], false);
        assert_eq!(body["region"], Value::Null, "the ocean is in no region");

        let (status, body) = test.get("/api/regions/which?bbox=42.45");
        assert_eq!(status, 400, "{body}");
        assert_eq!(body["error"], "invalid_request");
    }

    #[test]
    fn cache_usage_lists_every_part_and_clear_empties_only_the_chosen_one() {
        let test = TestHub::new();
        let cache = test.cache_dir();
        std::fs::write(cache.join("elev_spain_ign_test.tcel"), vec![0_u8; 2048]).unwrap();
        std::fs::write(cache.join("ortho_1024x1024_test.jpg"), vec![0_u8; 1024]).unwrap();
        std::fs::write(cache.join("osm_1_2_3_4.json"), vec![0_u8; 512]).unwrap();

        let (status, body) = test.get("/api/cache/usage");
        assert_eq!(status, 200, "{body}");
        assert_eq!(body["cache_dir"], cache.display().to_string());
        let parts = body["parts"].as_array().unwrap();
        let by_part = |name: &str| {
            parts
                .iter()
                .find(|part| part["part"] == name)
                .cloned()
                .unwrap()
        };
        assert_eq!(by_part("elevation")["bytes"], 2048);
        assert_eq!(by_part("ortho")["bytes"], 1024);
        assert_eq!(by_part("overpass")["bytes"], 512);
        assert!(by_part("regions")["bytes"].as_u64().unwrap() > 0);

        let (status, body) = test.post("/api/cache/clear", json!({ "part": "ortho" }));
        assert_eq!(status, 200, "{body}");
        assert_eq!(body["freed_bytes"], 1024);
        assert!(!cache.join("ortho_1024x1024_test.jpg").exists());
        assert!(cache.join("elev_spain_ign_test.tcel").exists());

        let (status, body) = test.post("/api/cache/clear", json!({ "part": "todo" }));
        assert_eq!(status, 409, "{body}");
    }

    #[test]
    fn update_decision_respects_the_period_and_the_daily_gate() {
        let now = parse_iso_date_unix("2026-09-05").unwrap() + 12 * 3600;
        let old = Some("2026-07-20");
        let fresh = Some("2026-09-03");

        assert!(should_refresh(old, UpdatePeriod::Monthly, None, now));
        assert!(should_refresh(old, UpdatePeriod::Weekly, None, now));
        assert!(!should_refresh(old, UpdatePeriod::Never, None, now));
        assert!(!should_refresh(fresh, UpdatePeriod::Monthly, None, now));
        assert!(
            !should_refresh(old, UpdatePeriod::Monthly, Some(now - 3600), now),
            "the check runs at most once a day"
        );
        assert!(should_refresh(
            old,
            UpdatePeriod::Monthly,
            Some(now - 2 * DAY_SECS),
            now
        ));
        assert!(!should_refresh(None, UpdatePeriod::Monthly, None, now));
        assert!(!should_refresh(
            Some("ayer"),
            UpdatePeriod::Monthly,
            None,
            now
        ));

        assert!(should_check_updates(None, now));
        assert!(!should_check_updates(Some(now), now));
        assert!(should_check_updates(Some(now - DAY_SECS), now));
    }

    #[test]
    fn queue_due_updates_enqueues_stale_regions_once_a_day() {
        let test = TestHub::new();
        let store = test.hub.store();
        let mut catalog = RegionCatalog::new(test.cache_dir());
        catalog.load().unwrap();
        let region = catalog.get("la-rioja").cloned().unwrap();
        store.write_region_meta(&region).unwrap();
        std::fs::create_dir_all(store.cells_dir("la-rioja")).unwrap();
        std::fs::write(store.cells_dir("la-rioja").join("manifest.json"), "{}").unwrap();
        let mut state = RegionState::downloading("la-rioja");
        state.status = RegionStatus::Ready;
        state.data_date = Some("2026-01-05".to_string());
        store.write_state(&state).unwrap();

        let now = parse_iso_date_unix("2026-09-05").unwrap();
        let due = test.hub.queue_due_updates(now);
        assert_eq!(due, vec!["la-rioja".to_string()]);
        assert!(
            test.hub.settings().last_update_check_unix.is_some(),
            "the check must be recorded"
        );

        test.hub.wait_for_idle();

        // Same day: no second check, so no second enqueue.
        assert!(test.hub.queue_due_updates(now + 3600).is_empty());
    }

    #[test]
    fn no_region_covers_a_box_when_the_index_is_missing_and_offline() {
        let dir = tempfile::tempdir().unwrap();
        let hub = RegionsHub::new(
            dir.path().join("cache"),
            dir.path().join("config"),
            Arc::new(MockHttpTransport::new()),
        );
        let bbox = BoundingBox::new(42.45, -2.46, 42.47, -2.43).unwrap();
        assert!(hub.suggestion_for_bbox(&bbox).is_none());
        let view = hub.which(&bbox);
        assert_eq!(view["covered"], false);
        assert_eq!(view["index_available"], false);
    }
}

#[cfg(test)]
mod rechunk_tests {
    use super::*;
    use serde_json::json;
    use std::path::PathBuf;
    use terracorsa_core_geo::providers::regions::{
        RegionGeometry, RegionInfo, RegionPolygon, REGION_FILTER_VERSION,
    };

    fn fixture_pbf() -> PathBuf {
        PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../core-geo/tests/fixtures/pueblo-inventado.osm.pbf")
    }

    fn fixture_region(id: &str) -> RegionInfo {
        let (min_lat, min_lon, max_lat, max_lon) = (40.1910, -5.5400, 40.1960, -5.5330);
        RegionInfo {
            id: id.to_string(),
            parent: Some("spain".to_string()),
            name: "Fixture".to_string(),
            pbf_url: "https://example.org/fixture-latest.osm.pbf".to_string(),
            updates_url: None,
            geometry: RegionGeometry {
                polygons: vec![RegionPolygon {
                    rings: vec![vec![
                        [min_lon, min_lat],
                        [max_lon, min_lat],
                        [max_lon, max_lat],
                        [min_lon, max_lat],
                        [min_lon, min_lat],
                    ]],
                }],
            },
        }
    }

    #[test]
    fn status_flags_an_old_filter_region_and_rechunk_rebuilds_it_without_downloading() {
        let dir = tempfile::tempdir().unwrap();
        let cache = dir.path().join("cache");
        std::fs::create_dir_all(cache.join("regions")).unwrap();
        let hub = RegionsHub::new(cache.clone(), dir.path().join("config"), Arc::new(CurlHttpTransport::default()));
        let store = hub.store();
        let region = fixture_region("fixture");
        store.write_region_meta(&region).unwrap();
        std::fs::create_dir_all(store.region_dir("fixture")).unwrap();
        std::fs::copy(fixture_pbf(), store.pbf_path("fixture")).unwrap();
        let mut state = RegionState::downloading("fixture");
        state.status = RegionStatus::Ready;
        state.data_date = Some("2026-09-03".to_string());
        state.filter_version = 0;
        store.write_state(&state).unwrap();

        let status = hub.status_view();
        let entry = status["regions"]
            .as_array()
            .and_then(|regions| regions.iter().find(|region| region["id"] == "fixture").cloned())
            .expect("installed region in the status view");
        assert_eq!(entry["needs_rechunk"], true, "an old filter must be advertised: {entry}");
        assert_eq!(entry["filter_version"], 0);

        hub.rechunk_region("fixture").expect("re-chunk must succeed offline");
        let state = store.read_state("fixture").expect("state.json");
        assert_eq!(state.filter_version, REGION_FILTER_VERSION);
        assert!(state.filter_signature.is_some());

        let status = hub.status_view();
        let entry = status["regions"]
            .as_array()
            .and_then(|regions| regions.iter().find(|region| region["id"] == "fixture").cloned())
            .expect("installed region in the status view");
        assert_eq!(entry["needs_rechunk"], false, "the region is current again: {entry}");
        assert!(entry["cells"].as_u64().unwrap_or(0) > 0);
    }

    #[test]
    fn rechunk_route_accepts_an_installed_region_and_rejects_a_missing_one() {
        let dir = tempfile::tempdir().unwrap();
        let cache = dir.path().join("cache");
        std::fs::create_dir_all(cache.join("regions")).unwrap();
        let hub = RegionsHub::new(cache, dir.path().join("config"), Arc::new(CurlHttpTransport::default()));
        let store = hub.store();
        let region = fixture_region("fixture");
        store.write_region_meta(&region).unwrap();
        std::fs::create_dir_all(store.region_dir("fixture")).unwrap();
        std::fs::copy(fixture_pbf(), store.pbf_path("fixture")).unwrap();
        let mut state = RegionState::downloading("fixture");
        state.status = RegionStatus::Ready;
        store.write_state(&state).unwrap();

        let route = route_for("POST", "/api/regions/rechunk").expect("rechunk route");
        let mut headers = std::collections::HashMap::new();
        headers.insert("content-type".to_string(), "application/json".to_string());
        let req = HttpRequest {
            method: "POST".to_string(),
            path: "/api/regions/rechunk".to_string(),
            query: String::new(),
            headers,
            body: json!({ "id": "fixture" }).to_string().into_bytes(),
        };
        let (code, body) = respond(&hub, route, &req);
        assert_eq!(code, 202, "unexpected body: {body}");
        assert_eq!(body["rechunking"], true);

        let req_missing = HttpRequest {
            method: "POST".to_string(),
            path: "/api/regions/rechunk".to_string(),
            query: String::new(),
            headers: std::collections::HashMap::new(),
            body: json!({ "id": "no-existe" }).to_string().into_bytes(),
        };
        let (code, body) = respond(&hub, route, &req_missing);
        assert_eq!(code, 409, "unexpected body: {body}");
        assert_eq!(body["error"], "rechunk_rejected");
    }

    #[test]
    fn a_second_rechunk_request_while_the_first_runs_starts_no_other_pass() {
        let dir = tempfile::tempdir().unwrap();
        let cache = dir.path().join("cache");
        std::fs::create_dir_all(cache.join("regions")).unwrap();
        let hub = RegionsHub::new(
            cache.clone(),
            dir.path().join("config"),
            Arc::new(CurlHttpTransport::default()),
        );
        let store = hub.store();
        let region = fixture_region("fixture");
        store.write_region_meta(&region).unwrap();
        std::fs::create_dir_all(store.region_dir("fixture")).unwrap();
        std::fs::copy(fixture_pbf(), store.pbf_path("fixture")).unwrap();
        let mut state = RegionState::downloading("fixture");
        state.status = RegionStatus::Ready;
        state.data_date = Some("2026-09-03".to_string());
        state.filter_version = 0;
        store.write_state(&state).unwrap();

        assert!(
            hub.rechunk_region_in_background("fixture".to_string())
                .expect("the first request starts the pass"),
            "the first request has to start the pass"
        );
        assert!(
            !hub.rechunk_region_in_background("fixture".to_string())
                .expect("the second request is answered"),
            "a region already rebuilding is not started again"
        );

        let deadline = std::time::Instant::now() + std::time::Duration::from_secs(60);
        while hub.is_rechunking("fixture") && std::time::Instant::now() < deadline {
            std::thread::sleep(std::time::Duration::from_millis(20));
        }
        assert!(!hub.is_rechunking("fixture"), "the pass has to finish");

        let state = store.read_state("fixture").expect("state.json");
        assert_eq!(state.status, RegionStatus::Ready);
        assert_eq!(
            state.filter_version,
            terracorsa_core_geo::providers::regions::REGION_FILTER_VERSION,
            "the cells are built once, with the current filter"
        );
        let status = hub.status_view();
        let entry = status["regions"]
            .as_array()
            .and_then(|regions| regions.iter().find(|region| region["id"] == "fixture").cloned())
            .expect("installed region in the status view");
        assert_eq!(entry["state"], "ready");
        assert_eq!(entry["chunking"], false);
    }

    #[test]
    fn settings_round_trip_and_missing_or_corrupt_files_fall_back_to_defaults() {
        let dir = tempfile::tempdir().unwrap();
        let cache = dir.path().join("cache");
        let config = dir.path().join("config");
        std::fs::create_dir_all(&cache).unwrap();
        std::fs::create_dir_all(&config).unwrap();
        let hub = RegionsHub::new(
            cache.clone(),
            config.clone(),
            Arc::new(CurlHttpTransport::default()),
        );

        // Missing file -> documented defaults (identical to previous default behavior).
        let defaults = hub.settings();
        assert_eq!(defaults, Settings::default());
        assert_eq!(defaults.horizon_km, DEFAULT_HORIZON_KM);
        assert_eq!(defaults.photo_resolution, PhotoResolution::Normal);
        assert_eq!(defaults.tree_density, TreeDensity::Normal);
        assert!(defaults.cache_ortho);
        assert!(defaults.cache_elevation);
        assert!(
            !defaults.official_roads,
            "la red oficial del IGN viene apagada"
        );

        // Save customized settings via POST /api/settings and verify reload from disk.
        let custom_cache = dir.path().join("custom_cache");
        std::fs::create_dir_all(&custom_cache).unwrap();
        let route = route_for("POST", "/api/settings").unwrap();
        let req = HttpRequest {
            method: "POST".to_string(),
            path: "/api/settings".to_string(),
            query: String::new(),
            headers: std::collections::HashMap::new(),
            body: json!({
                "language": "en",
                "update_period": "weekly",
                "when_uncovered": "auto_download",
                "cache_dir": custom_cache.display().to_string(),
                "cache_limit_mb": 2048,
                "cache_ortho": false,
                "cache_elevation": false,
                "photo_resolution": "high",
                "tree_density": "high",
                "horizon_km": 5,
                "official_roads": true,
                "fill_catastro_buildings": false,
                "surface_core": false
            })
            .to_string()
            .into_bytes(),
        };
        let (code, saved_view) = respond(&hub, route, &req);
        assert_eq!(code, 200, "unexpected error: {saved_view}");
        assert_eq!(saved_view["language"], "en");
        assert_eq!(saved_view["cache_limit_mb"], 2048);
        assert_eq!(saved_view["cache_ortho"], false);
        assert_eq!(saved_view["cache_elevation"], false);
        assert_eq!(saved_view["photo_resolution"], "high");
        assert_eq!(saved_view["tree_density"], "high");
        assert_eq!(saved_view["horizon_km"], 5);
        assert_eq!(saved_view["official_roads"], true);
        assert_eq!(saved_view["fill_catastro_buildings"], false);
        assert_eq!(saved_view["surface_core"], false);

        let reopened = RegionsHub::new(
            cache.clone(),
            config.clone(),
            Arc::new(CurlHttpTransport::default()),
        );
        let loaded = reopened.settings();
        assert_eq!(loaded.language.as_deref(), Some("en"));
        assert_eq!(
            loaded.cache_dir.as_deref(),
            Some(custom_cache.to_string_lossy().as_ref())
        );
        assert_eq!(loaded.cache_limit_mb, Some(2048));
        assert!(!loaded.cache_ortho);
        assert!(!loaded.cache_elevation);
        assert_eq!(loaded.photo_resolution, PhotoResolution::High);
        assert_eq!(loaded.tree_density, TreeDensity::High);
        assert_eq!(loaded.horizon_km, 5);
        assert!(loaded.official_roads, "el interruptor sobrevive al reinicio");
        assert!(
            !loaded.fill_catastro_buildings,
            "el interruptor del Catastro sobrevive al reinicio"
        );
        assert!(
            !loaded.surface_core,
            "el interruptor del núcleo de superficie sobrevive al reinicio"
        );

        // Corrupt JSON -> falls back cleanly to defaults without panicking.
        std::fs::write(config.join("settings.json"), b"{ corrupt json !!!").unwrap();
        let corrupt_hub =
            RegionsHub::new(cache, config, Arc::new(CurlHttpTransport::default()));
        assert_eq!(corrupt_hub.settings(), Settings::default());
    }

    #[test]
    fn the_resource_profile_is_remembered_and_an_old_file_falls_back_to_medium() {
        let dir = tempfile::tempdir().unwrap();
        let cache = dir.path().join("cache");
        let config = dir.path().join("config");
        std::fs::create_dir_all(&cache).unwrap();
        std::fs::create_dir_all(&config).unwrap();

        // A settings file from before the field existed, and one with an unknown profile.
        for (raw, density) in [
            (r#"{"tree_density":"high","horizon_km":5}"#, TreeDensity::High),
            (r#"{"profile":"turbo"}"#, TreeDensity::Normal),
        ] {
            std::fs::write(config.join("settings.json"), raw).unwrap();
            let hub = RegionsHub::new(
                cache.clone(),
                config.clone(),
                Arc::new(CurlHttpTransport::default()),
            );
            let loaded = hub.settings();
            assert_eq!(
                loaded.profile,
                ResourceProfile::Medium,
                "sin perfil válido se abre con el de por defecto: {raw}"
            );
            assert_eq!(loaded.tree_density, density, "los demás ajustes se leen igual: {raw}");
            assert_eq!(hub.settings_view()["profile"], "medium");
        }

        // Saving the fast profile keeps it in the file and gives it back after a restart.
        let hub = RegionsHub::new(
            cache.clone(),
            config.clone(),
            Arc::new(CurlHttpTransport::default()),
        );
        let route = route_for("POST", "/api/settings").unwrap();
        let req = HttpRequest {
            method: "POST".to_string(),
            path: "/api/settings".to_string(),
            query: String::new(),
            headers: std::collections::HashMap::new(),
            body: json!({ "profile": "fast" }).to_string().into_bytes(),
        };
        let (code, view) = respond(&hub, route, &req);
        assert_eq!(code, 200, "unexpected error: {view}");
        assert_eq!(view["profile"], "fast");
        assert_eq!(hub.settings().profile, ResourceProfile::Fast);

        let reopened = RegionsHub::new(
            cache,
            config.clone(),
            Arc::new(CurlHttpTransport::default()),
        );
        assert_eq!(reopened.settings().profile, ResourceProfile::Fast);
        let saved = std::fs::read_to_string(config.join("settings.json")).unwrap();
        assert!(
            saved.contains("\"profile\": \"fast\""),
            "el perfil se guarda con su nombre de siempre: {saved}"
        );

        let bad = HttpRequest {
            method: "POST".to_string(),
            path: "/api/settings".to_string(),
            query: String::new(),
            headers: std::collections::HashMap::new(),
            body: json!({ "profile": "turbo" }).to_string().into_bytes(),
        };
        let (code, body) = respond(&reopened, route, &bad);
        assert_eq!(code, 400, "un perfil desconocido se rechaza: {body}");
    }

    #[test]
    fn cache_dir_validation_rejects_relative_and_missing_paths() {
        let dir = tempfile::tempdir().unwrap();
        let hub = RegionsHub::new(
            dir.path().join("cache"),
            dir.path().join("config"),
            Arc::new(CurlHttpTransport::default()),
        );
        let route = route_for("POST", "/api/settings").unwrap();

        for bad in ["relative/path", "/definitely/missing/terracorsa_dir_xyz"] {
            let req = HttpRequest {
                method: "POST".to_string(),
                path: "/api/settings".to_string(),
                query: String::new(),
                headers: std::collections::HashMap::new(),
                body: json!({ "cache_dir": bad }).to_string().into_bytes(),
            };
            let (code, body) = respond(&hub, route, &req);
            assert_eq!(code, 400, "must reject '{bad}': {body}");
            assert_eq!(body["error"], "invalid_cache_dir");
        }
    }

    #[test]
    fn prune_cache_deletes_oldest_ortho_and_elev_first_and_never_touches_regions() {
        use std::time::{Duration, SystemTime};

        let dir = tempfile::tempdir().unwrap();
        let cache = dir.path().join("cache");
        let regions_dir = cache.join("regions").join("sample-region");
        let textures_dir = cache.join("textures");
        std::fs::create_dir_all(&regions_dir).unwrap();
        std::fs::create_dir_all(&textures_dir).unwrap();

        let region_file = regions_dir.join("data.pbf");
        std::fs::write(&region_file, vec![1_u8; 400]).unwrap();
        let texture_file = textures_dir.join("asphalt.png");
        std::fs::write(&texture_file, vec![2_u8; 200]).unwrap();

        let now = SystemTime::now();
        let set_age = |path: &Path, secs_ago: u64| {
            let file = std::fs::OpenOptions::new().write(true).open(path).unwrap();
            file.set_modified(now - Duration::from_secs(secs_ago)).unwrap();
        };

        let ortho_old = cache.join("ortho_old.png");
        let elev_mid = cache.join("elev_mid.bin");
        let ortho_new = cache.join("ortho_new.png");
        let osm_old = cache.join("osm_old.json");

        std::fs::write(&ortho_old, vec![3_u8; 300]).unwrap();
        set_age(&ortho_old, 300);
        std::fs::write(&elev_mid, vec![4_u8; 300]).unwrap();
        set_age(&elev_mid, 200);
        std::fs::write(&ortho_new, vec![5_u8; 300]).unwrap();
        set_age(&ortho_new, 50);
        std::fs::write(&osm_old, vec![6_u8; 300]).unwrap();
        set_age(&osm_old, 500);

        // Total = 400 (regions) + 200 (textures) + 300*4 (transient) = 1800 bytes.
        // Target limit = 1200 bytes -> must delete 600 bytes = ortho_old (300) + elev_mid (300).
        // Even though osm_old is older (500s), ortho_/elev_ are deleted before osm_, and regions/textures never.
        let report = prune_cache_to_limit(&cache, 1200);
        assert_eq!(report.deleted_files, 2);
        assert_eq!(report.freed_bytes, 600);
        assert!(!ortho_old.exists(), "oldest ortho must be pruned first");
        assert!(!elev_mid.exists(), "second oldest ortho/elev must be pruned");
        assert!(ortho_new.exists(), "newest ortho must remain under limit");
        assert!(osm_old.exists(), "osm must remain while ortho/elev freed enough");
        assert!(region_file.exists(), "regions must never be pruned");
        assert!(texture_file.exists(), "textures must never be pruned");

        // Now prune tightly to 500 bytes (below regions+textures=600): all remaining transient
        // files (ortho_new + osm_old) are deleted, while regions and textures stay intact.
        let report2 = prune_cache_to_limit(&cache, 500);
        assert_eq!(report2.deleted_files, 2);
        assert!(!ortho_new.exists());
        assert!(!osm_old.exists());
        assert!(region_file.exists(), "regions must never be auto-deleted");
        assert!(texture_file.exists(), "textures must never be auto-deleted");
    }

    #[test]
    fn cache_usage_includes_textures_part() {
        let dir = tempfile::tempdir().unwrap();
        let cache = dir.path().join("cache");
        let textures_dir = cache.join("textures");
        std::fs::create_dir_all(&textures_dir).unwrap();
        std::fs::write(textures_dir.join("grass.png"), vec![9_u8; 128]).unwrap();

        let hub = RegionsHub::new(
            cache,
            dir.path().join("config"),
            Arc::new(CurlHttpTransport::default()),
        );
        let usage = hub.cache_usage();
        let parts = usage["parts"].as_array().unwrap();
        let textures_part = parts.iter().find(|p| p["part"] == "textures").unwrap();
        assert_eq!(textures_part["files"], 1);
        assert_eq!(textures_part["bytes"], 128);
    }
}
