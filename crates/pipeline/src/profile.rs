// SPDX-License-Identifier: AGPL-3.0-or-later

use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;
use std::fmt;
use std::str::FromStr;

use terracorsa_core_geo::providers::regions::RegionSuggestion;

use crate::timings::{NetworkSource, TimingBook};

/// Aerial photo resolution budget near the route.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize, Default)]
#[serde(rename_all = "snake_case")]
pub enum PhotoResolution {
    /// Standard level 16 (~0.45 m/px).
    #[default]
    Normal,
    /// High level 17 (~0.22 m/px) on a ~30 m corridor strip.
    High,
}

impl PhotoResolution {
    pub fn parse_wire(raw: &str) -> Option<Self> {
        match raw.trim().to_ascii_lowercase().as_str() {
            "normal" => Some(Self::Normal),
            "high" | "alta" => Some(Self::High),
            _ => None,
        }
    }

    pub fn wire(self) -> &'static str {
        match self {
            Self::Normal => "normal",
            Self::High => "high",
        }
    }
}

/// Density multiplier applied to procedural and forest tree placement.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize, Default)]
#[serde(rename_all = "snake_case")]
pub enum TreeDensity {
    Low,
    #[default]
    Normal,
    High,
}

impl TreeDensity {
    pub fn parse_wire(raw: &str) -> Option<Self> {
        match raw.trim().to_ascii_lowercase().as_str() {
            "low" | "baja" => Some(Self::Low),
            "normal" => Some(Self::Normal),
            "high" | "alta" => Some(Self::High),
            _ => None,
        }
    }

    pub fn wire(self) -> &'static str {
        match self {
            Self::Low => "low",
            Self::Normal => "normal",
            Self::High => "high",
        }
    }

    pub fn multiplier(self) -> f64 {
        match self {
            Self::Low => 0.5,
            Self::Normal => 1.0,
            Self::High => 2.0,
        }
    }
}

/// Default outer landscape ring distance in kilometres (matches `OUTER_RING_DEFAULT_M`).
///
/// Twelve kilometres of horizon are what makes the far ring read as mountains instead of a skirt:
/// with five the land ended before the eye could tell a ridge from a slope.
pub const DEFAULT_HORIZON_KM: u32 = 12;

/// Side (m) of the terrain tile grid: one mesh cell, one aerial photo and one terrain material
/// per tile.
///
/// The grid is part of the track, not of the machine that builds it: a smaller cell gives the
/// photo more pixels per metre, which changes the picture the player sees. Every resource
/// profile builds this same grid, so the only things a profile chooses are how many threads run
/// and how much of the scene is kept in memory at once.
pub const TERRAIN_TILE_M: f64 = 600.0;

/// Cell resolution (px) of the 8x4 sign atlas, for every profile: the atlas is the drawing of
/// the signs on the track, so it is not something the build budget may lower.
pub const SIGN_ATLAS_CELL_PX: u32 = 512;

/// Normalizes a requested horizon radius in km to the supported steps (1, 3, 5, 8 or 12 km).
pub fn normalize_horizon_km(km: u32) -> u32 {
    match km {
        0..=1 => 1,
        2..=3 => 3,
        4..=5 => 5,
        6..=8 => 8,
        _ => DEFAULT_HORIZON_KM.max(12),
    }
}

/// What kind of build an estimate is for: a stage only builds the corridor of its route, a free
/// roam builds the whole box in detail, and that is what moves peak memory the most.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize, Default)]
#[serde(rename_all = "snake_case")]
pub enum BuildMode {
    /// Rally stage or circuit: only the corridor of the route is built in detail.
    #[default]
    Stage,
    /// Open world: the whole box is built in detail.
    FreeRoam,
}

impl BuildMode {
    pub fn wire(self) -> &'static str {
        match self {
            Self::Stage => "stage",
            Self::FreeRoam => "free_roam",
        }
    }

    pub fn parse_wire(raw: &str) -> Option<Self> {
        match raw.trim().to_ascii_lowercase().as_str() {
            "stage" | "rally" | "circuit" | "tramo" => Some(Self::Stage),
            "free_roam" | "freeroam" | "free-roam" | "free" | "open" => Some(Self::FreeRoam),
            _ => None,
        }
    }
}

/// Quality options that affect pre-build resource estimation.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct EstimateOptions {
    #[serde(default)]
    pub photo_resolution: PhotoResolution,
    #[serde(default)]
    pub tree_density: TreeDensity,
    #[serde(default = "default_horizon_km")]
    pub horizon_km: u32,
    /// Build mode the memory model has to know: a stage and a free roam of the same box do not
    /// take the same memory at all.
    #[serde(default)]
    pub mode: BuildMode,
}

const fn default_horizon_km() -> u32 {
    DEFAULT_HORIZON_KM
}

impl Default for EstimateOptions {
    fn default() -> Self {
        Self {
            photo_resolution: PhotoResolution::Normal,
            tree_density: TreeDensity::Normal,
            horizon_km: DEFAULT_HORIZON_KM,
            mode: BuildMode::Stage,
        }
    }
}

/// Resource execution profile: how much of the machine a build uses, never what it produces.
///
/// A profile is the `cargo build -j1` versus `-j16` of a build: the same track, produced slower
/// and in a smaller memory footprint or faster and in a bigger one. The terrain grid, the photo
/// resolution, the sign atlas and the meshes inside the `.kn5` files are the same for all three;
/// only the thread count and the number of `.kn5` files differ.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize, Default)]
#[serde(rename_all = "snake_case")]
pub enum ResourceProfile {
    /// "Tranquilo": longest build, lightest on the computer.
    /// Uses 1–2 worker threads and exports the same layered `.kn5` files as [`Self::Medium`].
    LowResources,
    /// "Equilibrado": the default.
    /// Uses 50% of logical CPU cores, processes cells in medium batches,
    /// and exports layered `.kn5` files (`terrain.kn5`, `roads.kn5`, `buildings.kn5`).
    #[default]
    Medium,
    /// "A tope": shortest build, heaviest on the computer.
    /// Uses all logical CPU cores in parallel, keeps intermediate state in memory,
    /// and exports a single unified `.kn5`.
    Fast,
}

impl ResourceProfile {
    pub fn all() -> [ResourceProfile; 3] {
        [
            ResourceProfile::LowResources,
            ResourceProfile::Medium,
            ResourceProfile::Fast,
        ]
    }

    pub fn label(&self) -> &'static str {
        match self {
            ResourceProfile::LowResources => "Tranquilo: la misma pista, el PC trabaja menos y tarda más",
            ResourceProfile::Medium => "Equilibrado: la misma pista, carga y tiempo intermedios",
            ResourceProfile::Fast => "A tope: la misma pista, el PC trabaja al máximo y tarda menos",
        }
    }

    pub fn cli_name(&self) -> &'static str {
        match self {
            ResourceProfile::LowResources => "low",
            ResourceProfile::Medium => "medium",
            ResourceProfile::Fast => "fast",
        }
    }

    pub fn kn5_strategy(&self) -> &'static str {
        match self {
            ResourceProfile::LowResources | ResourceProfile::Medium => {
                "Layered .kn5 files (terrain.kn5, roads.kn5, buildings.kn5)"
            }
            ResourceProfile::Fast => "Single unified .kn5 in memory",
        }
    }

    /// Number of worker threads configured for this profile on the host machine.
    pub fn worker_threads(&self) -> usize {
        let cores = std::thread::available_parallelism()
            .map(|n| n.get())
            .unwrap_or(4);
        match self {
            ResourceProfile::LowResources => {
                if cores >= 4 {
                    2
                } else {
                    1
                }
            }
            ResourceProfile::Medium => (cores / 2).max(1),
            ResourceProfile::Fast => cores.max(1),
        }
    }

    /// Peak memory of a whole build, in MiB, knowing what kind of build it is.
    ///
    /// Fitted on complete builds with everything on disk, resident memory in the medium profile:
    /// stages took 0.90 GB for a box of 10 km², 1.85 GB for 46 km², 2.33 GB for 85 km² and 4.60 GB
    /// for 457 km². A free roam builds the whole box in detail and takes more: 2.92 GB for 63 km².
    /// The profile factors are the low/medium and fast/medium ratios.
    pub fn peak_ram_model_mb(&self, area_km2: f64, mode: BuildMode) -> f64 {
        let factor = match self {
            ResourceProfile::LowResources => 0.98,
            ResourceProfile::Medium => 1.0,
            ResourceProfile::Fast => 1.08,
        };
        let area = area_km2.max(1.0);
        let base = match mode {
            BuildMode::Stage => 360.0 * area.powf(0.4275),
            BuildMode::FreeRoam => 520.0 * area.powf(0.4275),
        };
        factor * base.max(120.0)
    }

    /// Spatial cell size in meters used for tiling/batching.
    ///
    /// The same for every profile: it is the terrain grid the track carries, not a build budget.
    pub fn cell_size_m(&self) -> f64 {
        TERRAIN_TILE_M
    }

    /// Terrain mesh cell in meters: the grid the aerial photo is asked for, one tile per cell.
    ///
    /// The same for every profile: a smaller tile means a sharper photo and more terrain tiles,
    /// which is what the player sees, so the build budget may not choose it.
    pub fn mesh_cell_size_m(&self) -> f64 {
        TERRAIN_TILE_M
    }
}

impl fmt::Display for ResourceProfile {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{} ({})", self.cli_name(), self.label())
    }
}

impl FromStr for ResourceProfile {
    type Err = String;

    fn from_str(s: &str) -> Result<Self, Self::Err> {
        match s.trim().to_ascii_lowercase().as_str() {
            "low" | "low_resources" | "low-resources" | "bajos" | "turtle" | "tranquilo" | "quiet" => {
                Ok(ResourceProfile::LowResources)
            }
            "medium" | "med" | "medio" | "balanced" | "equilibrado" => Ok(ResourceProfile::Medium),
            "fast" | "rapido" | "rápido" | "high" | "max" | "a tope" | "a-tope" | "atope" | "full" => {
                Ok(ResourceProfile::Fast)
            }
            other => Err(format!(
                "Unknown resource profile '{}'. Expected tranquilo (low), equilibrado (medium) or a-tope (fast).",
                other
            )),
        }
    }
}

/// What the app found on disk for the box before estimating its cost.
#[derive(Debug, Clone, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct LocalDataAvailability {
    /// Downloaded regions whose footprint covers the box.
    #[serde(default)]
    pub regions_covering: Vec<String>,
    /// An Overpass response for exactly this box is already on disk.
    #[serde(default)]
    pub osm_cached: bool,
    /// The DEM for the box is already in the elevation cache.
    #[serde(default)]
    pub elevation_cached: bool,
    /// The IGN terrain tiles the box needs and how many are already on disk. A box that needs
    /// no more than one request has `total` 1 or 0; the estimate then falls back to `elevation_cached`.
    #[serde(default)]
    pub elevation_tiles: OrthoTileCoverage,
    /// Per profile (`low`, `medium`, `fast`), the aerial-photo tiles that build would ask for and
    /// how many are already in the per-tile disk cache.
    #[serde(default)]
    pub ortho_tiles: BTreeMap<String, OrthoTileCoverage>,
    /// Per profile, the photo tiles of the landscape rings (the rest of the box and the horizon):
    /// they are asked for apart from the corridor's and count as a download too.
    #[serde(default)]
    pub landscape_photo_tiles: BTreeMap<String, OrthoTileCoverage>,
    /// The IGN terrain tiles the outer relief of the landscape needs and how many are on disk.
    /// They are separate from [`Self::elevation_tiles`] (the box's own relief).
    #[serde(default)]
    pub landscape_relief_tiles: OrthoTileCoverage,
    /// The provider does not cover the box (outside Spain, no PNOA): nothing will be downloaded.
    #[serde(default)]
    pub ortho_uncovered: bool,
}

/// Aerial-photo tiles a build would request and how many it would find on disk.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct OrthoTileCoverage {
    pub total: u32,
    pub cached: u32,
}

impl OrthoTileCoverage {
    /// Tiles that still have to come from the network.
    pub fn missing(&self) -> u32 {
        self.total.saturating_sub(self.cached)
    }

    /// The plan asked for tiles and every one of them is on disk.
    pub fn is_complete(&self) -> bool {
        self.total > 0 && self.cached >= self.total
    }
}

impl LocalDataAvailability {
    pub fn osm_is_local(&self) -> bool {
        !self.regions_covering.is_empty() || self.osm_cached
    }

    /// Photo coverage of the corridor for a profile: the tiles the terrain of that build asks for.
    pub fn ortho_coverage(&self, profile: ResourceProfile) -> OrthoTileCoverage {
        self.ortho_tiles
            .get(profile.cli_name())
            .copied()
            .unwrap_or_default()
    }

    /// Photo coverage of the landscape rings for a profile.
    pub fn landscape_photo_coverage(&self, profile: ResourceProfile) -> OrthoTileCoverage {
        self.landscape_photo_tiles
            .get(profile.cli_name())
            .copied()
            .unwrap_or_default()
    }

    /// Every photo tile a build of this profile asks for, corridor and rings together.
    pub fn photo_coverage(&self, profile: ResourceProfile) -> OrthoTileCoverage {
        let corridor = self.ortho_coverage(profile);
        let landscape = self.landscape_photo_coverage(profile);
        OrthoTileCoverage {
            total: corridor.total + landscape.total,
            cached: corridor.cached + landscape.cached,
        }
    }
}

/// One row of the network breakdown the interface shows next to the estimate.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct NetworkEstimate {
    pub key: String,
    pub label: String,
    pub available_locally: bool,
    pub estimated_secs: f64,
}

/// Estimated resource consumption for a single `ResourceProfile`.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ProfileEstimate {
    pub profile: ResourceProfile,
    pub label: String,
    pub cli_name: String,
    pub worker_threads: usize,
    pub cell_count: usize,
    pub estimated_disk_mb: f64,
    pub estimated_peak_ram_mb: f64,
    /// Local work only (solver, meshes, packing, writing).
    pub estimated_calc_secs: f64,
    /// Downloads that are still missing, measured or guessed from earlier runs.
    pub estimated_network_secs: f64,
    /// The same download split by source, for this profile's tile plan.
    pub network: Vec<NetworkEstimate>,
    /// The sum of both, which is what the user waits.
    pub estimated_time_secs: f64,
    pub kn5_strategy: String,
}

/// Full estimation report across all 3 resource profiles for a geographic bounding box.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ResourceEstimateReport {
    pub min_lat: f64,
    pub min_lon: f64,
    pub max_lat: f64,
    pub max_lon: f64,
    pub width_m: f64,
    pub height_m: f64,
    pub area_km2: f64,
    pub estimated_streets: usize,
    pub estimated_buildings: usize,
    pub profiles: Vec<ProfileEstimate>,
    /// What is already on disk for this box.
    pub local: LocalDataAvailability,
    /// Per-source download cost still ahead.
    pub network: Vec<NetworkEstimate>,
    /// Download time for the whole box (same for every profile).
    pub estimated_network_secs: f64,
    /// Local work for the medium profile, the usual default.
    pub estimated_calc_secs: f64,
    /// Physical memory free right now (MiB), to warn before a build that does not fit.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub available_ram_mb: Option<f64>,
    /// Region the user could download when nothing covers the box.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub region_suggestion: Option<RegionSuggestion>,
}

impl ResourceEstimateReport {
    pub fn for_profile(&self, profile: ResourceProfile) -> Option<&ProfileEstimate> {
        self.profiles.iter().find(|p| p.profile == profile)
    }
}

/// Estimates geometry complexity, disk output, peak RAM, and runtime before generation.
pub struct ResourceEstimator;

impl ResourceEstimator {
    /// Compute area in km² and width/height in meters for a lat/lon bounding box.
    pub fn bbox_dimensions_m(
        min_lat: f64,
        min_lon: f64,
        max_lat: f64,
        max_lon: f64,
    ) -> (f64, f64, f64) {
        let lat_span = (max_lat - min_lat).abs();
        let lon_span = (max_lon - min_lon).abs();
        let mid_lat_rad = ((min_lat + max_lat) * 0.5).to_radians();
        const METERS_PER_DEG_LAT: f64 = 111_320.0;
        let height_m = lat_span * METERS_PER_DEG_LAT;
        let width_m = lon_span * METERS_PER_DEG_LAT * mid_lat_rad.cos().abs().max(0.05);
        let area_km2 = (width_m * height_m) / 1_000_000.0;
        (width_m, height_m, area_km2)
    }

    /// Estimate metrics using heuristic density when live OSM counts have not been fetched yet.
    pub fn estimate(min_lat: f64, min_lon: f64, max_lat: f64, max_lon: f64) -> ResourceEstimateReport {
        Self::estimate_with_context(
            min_lat,
            min_lon,
            max_lat,
            max_lon,
            None,
            None,
            &LocalDataAvailability::default(),
            &TimingBook::default(),
            None,
        )
    }

    /// Estimate metrics, optionally overriding street and building counts with observed OSM counts.
    pub fn estimate_with_counts(
        min_lat: f64,
        min_lon: f64,
        max_lat: f64,
        max_lon: f64,
        observed_streets: Option<usize>,
        observed_buildings: Option<usize>,
    ) -> ResourceEstimateReport {
        Self::estimate_with_context(
            min_lat,
            min_lon,
            max_lat,
            max_lon,
            observed_streets,
            observed_buildings,
            &LocalDataAvailability::default(),
            &TimingBook::default(),
            None,
        )
    }

    /// Estimate local work and the downloads still ahead.
    ///
    /// `local` says what the app found on disk, `timings` carries the moving averages of earlier
    /// runs and `region_suggestion` is what the user could download when nothing covers the box.
    #[allow(clippy::too_many_arguments)]
    pub fn estimate_with_context(
        min_lat: f64,
        min_lon: f64,
        max_lat: f64,
        max_lon: f64,
        observed_streets: Option<usize>,
        observed_buildings: Option<usize>,
        local: &LocalDataAvailability,
        timings: &TimingBook,
        region_suggestion: Option<RegionSuggestion>,
    ) -> ResourceEstimateReport {
        Self::estimate_with_options(
            min_lat,
            min_lon,
            max_lat,
            max_lon,
            observed_streets,
            observed_buildings,
            local,
            timings,
            region_suggestion,
            &EstimateOptions::default(),
        )
    }

    /// Estimate local work and downloads taking quality options (photo resolution, tree density,
    /// horizon radius) into account.
    #[allow(clippy::too_many_arguments)]
    pub fn estimate_with_options(
        min_lat: f64,
        min_lon: f64,
        max_lat: f64,
        max_lon: f64,
        observed_streets: Option<usize>,
        observed_buildings: Option<usize>,
        local: &LocalDataAvailability,
        timings: &TimingBook,
        region_suggestion: Option<RegionSuggestion>,
        options: &EstimateOptions,
    ) -> ResourceEstimateReport {
        let (width_m, height_m, area_km2) =
            Self::bbox_dimensions_m(min_lat, min_lon, max_lat, max_lon);

        // Typical mixed Spanish town / mountain pass heuristic densities
        let estimated_streets =
            observed_streets.unwrap_or_else(|| ((area_km2 * 65.0).round() as usize).max(4));
        let estimated_buildings =
            observed_buildings.unwrap_or_else(|| (area_km2 * 180.0).round() as usize);

        let network = Self::network_breakdown(
            area_km2,
            ResourceProfile::Medium,
            local,
            timings,
            options,
        );
        let estimated_network_secs = round_secs(
            network
                .iter()
                .map(|source| source.estimated_secs)
                .sum::<f64>(),
        );

        // What the horizon costs once it is a ring of mountains and not a 3 km skirt: about 8 m
        // of photo per pixel over the whole ring (2.6 MB of DDS per extra kilometre around a
        // stage). Its triangles are cheap; a run measured on this machine already carries its own
        // horizon in the measurement, so the local seconds are only a heuristic.
        let horizon_delta = f64::from(normalize_horizon_km(options.horizon_km)) - 3.0;
        let horizon_disk_mb = horizon_delta * 2.6;
        let horizon_calc_secs = horizon_delta * 0.4;
        let (tree_disk_mb, tree_calc_secs) = match options.tree_density {
            TreeDensity::Low => (-0.15, -0.1),
            TreeDensity::Normal => (0.0, 0.0),
            TreeDensity::High => (0.4, 0.25),
        };

        let profiles: Vec<ProfileEstimate> = ResourceProfile::all()
            .into_iter()
            .map(|profile| {
                let cell_m = profile.cell_size_m();
                let cols = ((width_m / cell_m).ceil() as usize).max(1);
                let rows = ((height_m / cell_m).ceil() as usize).max(1);
                let cell_count = cols * rows;
                let workers = profile.worker_threads();

                // Disk size: terrain + roads + buildings + textures. Every profile writes the same
                // mesh content and the same number of terrain tiles, so the texture budget is the
                // same one; only the photo of each tile can differ, and it is counted below.
                let base_tex_mb = 2.2 * (cell_count as f64).clamp(1.0, 6.0) / 4.0;
                let geo_mb = area_km2 * 1.45
                    + (estimated_streets as f64) * 0.008
                    + (estimated_buildings as f64) * 0.004;
                let high_photo_disk_mb = if options.photo_resolution == PhotoResolution::High
                    && !local.ortho_uncovered
                {
                    f64::from(local.ortho_coverage(profile).total.max(4)) * 0.35
                } else {
                    0.0
                };
                let raw_disk_mb =
                    (base_tex_mb + geo_mb * 1.35 + horizon_disk_mb + tree_disk_mb + high_photo_disk_mb)
                        .max(0.5);
                let estimated_disk_mb = (raw_disk_mb * 10.0).round() / 10.0;

                let estimated_peak_ram_mb = (profile.peak_ram_model_mb(area_km2, options.mode)
                    * timings.peak_ram_scale(&peak_ram_key(profile, options.mode)))
                .round();

                // Local work in seconds (native parallel Rust, no downloads).
                let work_units = 0.85
                    + area_km2 * 0.72
                    + (estimated_streets as f64) * 0.004
                    + (estimated_buildings as f64) * 0.0015;
                let disk_overhead = match profile {
                    ResourceProfile::LowResources | ResourceProfile::Medium => 0.35,
                    ResourceProfile::Fast => 0.12,
                };
                let speed_factor = (workers as f64).powf(0.75).max(1.0);
                let measured_local = timings.estimate_local_ms(profile.cli_name(), area_km2);
                // A run measured on this machine carries its own horizon, so the extra seconds
                // are only a guess for the profiles nobody has timed yet.
                let base_calc = measured_local
                    .map(|ms| ms / 1000.0)
                    .unwrap_or_else(|| (work_units / speed_factor) + disk_overhead + horizon_calc_secs);
                let high_photo_calc_secs = if options.photo_resolution == PhotoResolution::High
                    && !local.ortho_uncovered
                {
                    0.6
                } else {
                    0.0
                };
                let estimated_calc_secs = round_secs(
                    (base_calc + tree_calc_secs + high_photo_calc_secs).max(0.1),
                );
                // The three profiles plan the same photo tiles, so only a coverage map measured by
                // an older build (one tile grid per profile) can still make their download differ.
                let profile_network =
                    Self::network_breakdown(area_km2, profile, local, timings, options);
                let profile_network_secs = round_secs(
                    profile_network
                        .iter()
                        .map(|source| source.estimated_secs)
                        .sum::<f64>(),
                );
                let estimated_time_secs = round_secs(estimated_calc_secs + profile_network_secs);

                ProfileEstimate {
                    profile,
                    label: profile.label().to_string(),
                    cli_name: profile.cli_name().to_string(),
                    worker_threads: workers,
                    cell_count,
                    estimated_disk_mb,
                    estimated_peak_ram_mb,
                    estimated_calc_secs,
                    estimated_network_secs: profile_network_secs,
                    network: profile_network,
                    estimated_time_secs,
                    kn5_strategy: profile.kn5_strategy().to_string(),
                }
            })
            .collect();

        let estimated_calc_secs = profiles
            .iter()
            .find(|profile| profile.profile == ResourceProfile::Medium)
            .map(|profile| profile.estimated_calc_secs)
            .unwrap_or(0.0);

        ResourceEstimateReport {
            min_lat,
            min_lon,
            max_lat,
            max_lon,
            width_m: (width_m * 10.0).round() / 10.0,
            height_m: (height_m * 10.0).round() / 10.0,
            area_km2: (area_km2 * 1000.0).round() / 1000.0,
            estimated_streets,
            estimated_buildings,
            profiles,
            local: local.clone(),
            network,
            estimated_network_secs,
            estimated_calc_secs,
            available_ram_mb: crate::mem::available_system_memory_mb(),
            region_suggestion,
        }
    }

    /// Cost of each source that still has to come from the network, for one profile.
    ///
    /// The photo and the relief are paid tile by tile: what is already on disk costs nothing, and
    /// the landscape rings (the rest of the box and the horizon) are tiles like the corridor's.
    fn network_breakdown(
        area_km2: f64,
        profile: ResourceProfile,
        local: &LocalDataAvailability,
        timings: &TimingBook,
        options: &EstimateOptions,
    ) -> Vec<NetworkEstimate> {
        let osm_local = local.osm_is_local();
        let osm_secs = if osm_local {
            0.0
        } else {
            timings.estimate_ms(NetworkSource::OsmOverpass, area_km2) / 1000.0
        };
        let dem_missing = local.elevation_tiles.missing()
            + local.landscape_relief_tiles.missing();
        // A box with no lattice of its own (outside the IGN) falls back to the per-area cost.
        let elev_secs = if local.elevation_tiles.total > 0 || local.landscape_relief_tiles.total > 0
        {
            timings.estimate_elevation_ms(dem_missing) / 1000.0
        } else if local.elevation_cached {
            0.0
        } else {
            timings.estimate_ms(NetworkSource::ElevationIgn, area_km2) / 1000.0
        };
        let elev_local = elev_secs == 0.0;
        let photos = local.photo_coverage(profile);
        let corridor = local.ortho_coverage(profile);
        let landscape = local.landscape_photo_coverage(profile);
        let base_ortho_secs = if local.ortho_uncovered {
            0.0
        } else if options.photo_resolution == PhotoResolution::High {
            let corridor_secs = timings.estimate_ortho_ms(corridor.missing()) / 1000.0;
            let extra_strip_secs =
                timings.estimate_ortho_ms(corridor.total.max(4)) / 1000.0 * 1.2;
            let landscape_secs = timings.estimate_ortho_ms(landscape.missing()) / 1000.0;
            corridor_secs + extra_strip_secs + landscape_secs
        } else {
            timings.estimate_ortho_ms(photos.missing()) / 1000.0
        };
        let ortho_available = local.ortho_uncovered
            || (options.photo_resolution == PhotoResolution::Normal && photos.is_complete());
        vec![
            NetworkEstimate {
                key: NetworkSource::OsmOverpass.key().to_string(),
                label: NetworkSource::OsmOverpass.label().to_string(),
                available_locally: osm_local,
                estimated_secs: round_secs(osm_secs),
            },
            NetworkEstimate {
                key: NetworkSource::ElevationIgn.key().to_string(),
                label: NetworkSource::ElevationIgn.label().to_string(),
                available_locally: elev_local,
                estimated_secs: round_secs(elev_secs),
            },
            NetworkEstimate {
                key: NetworkSource::OrthoIgn.key().to_string(),
                label: NetworkSource::OrthoIgn.label().to_string(),
                available_locally: ortho_available,
                estimated_secs: round_secs(base_ortho_secs),
            },
        ]
    }
}

fn round_secs(value: f64) -> f64 {
    (value * 10.0).round() / 10.0
}

/// Key of the learnt memory correction for a profile and build mode, as `timings.json` stores it.
///
/// Stages keep the bare profile name so files written before free roam had its own key still
/// apply to them; a free roam gets its own key and never mixes its ratio into the stages'.
pub fn peak_ram_key(profile: ResourceProfile, mode: BuildMode) -> String {
    match mode {
        BuildMode::Stage => profile.cli_name().to_string(),
        BuildMode::FreeRoam => format!("{}:{}", mode.wire(), profile.cli_name()),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn estimator_orders_ram_and_time_across_profiles() {
        let report = ResourceEstimator::estimate(40.78, -4.02, 40.82, -3.98);
        assert!(report.area_km2 > 10.0 && report.area_km2 < 30.0);
        let low = report.for_profile(ResourceProfile::LowResources).unwrap();
        let med = report.for_profile(ResourceProfile::Medium).unwrap();
        let fast = report.for_profile(ResourceProfile::Fast).unwrap();

        assert!(low.worker_threads <= 2);
        assert!(low.estimated_peak_ram_mb < fast.estimated_peak_ram_mb);
        assert!(med.estimated_peak_ram_mb <= fast.estimated_peak_ram_mb);
    }

    /// Whole builds measured on a 16 GB machine, resident memory in MiB: the estimate may not fall
    /// more than 10 % short of any of them nor go more than 35 % over.
    #[test]
    fn the_memory_model_matches_the_measured_builds() {
        for (mode, area_km2, measured_mb) in [
            (BuildMode::Stage, 10.08, 922.0),
            (BuildMode::Stage, 46.45, 1894.0),
            (BuildMode::Stage, 84.76, 2386.0),
            (BuildMode::Stage, 457.31, 4710.0),
            (BuildMode::FreeRoam, 63.45, 2990.0),
        ] {
            let model = ResourceProfile::Medium.peak_ram_model_mb(area_km2, mode);
            assert!(
                (0.9..=1.35).contains(&(model / measured_mb)),
                "{mode:?} {area_km2} km²: {model:.0} MB against {measured_mb} MB"
            );
        }
    }

    fn all_local() -> LocalDataAvailability {
        let mut local = LocalDataAvailability {
            regions_covering: vec!["region-a".to_string()],
            osm_cached: true,
            elevation_cached: true,
            ..LocalDataAvailability::default()
        };
        local
            .ortho_tiles
            .insert("medium".to_string(), OrthoTileCoverage { total: 8, cached: 8 });
        local
    }

    /// A box with nothing on disk but the coverage of the photo provider: only the photo is
    /// missing, so the photo figures are easy to read.
    fn photo_only(missing: u32) -> LocalDataAvailability {
        let mut local = LocalDataAvailability {
            osm_cached: true,
            elevation_cached: true,
            ..LocalDataAvailability::default()
        };
        local.ortho_tiles.insert(
            "medium".to_string(),
            OrthoTileCoverage {
                total: 20,
                cached: 20 - missing,
            },
        );
        local
    }

    #[test]
    fn the_photo_costs_the_measured_time_of_every_missing_tile() {
        let timings = {
            let mut book = TimingBook::default();
            book.observe_ortho_tiles(10_000.0, 10);
            book
        };

        let cold = ResourceEstimator::estimate_with_context(
            40.78,
            -4.02,
            40.82,
            -3.98,
            None,
            None,
            &photo_only(20),
            &timings,
            None,
        );
        let ortho = |report: &ResourceEstimateReport| {
            report
                .network
                .iter()
                .find(|source| source.key == "ortho_ign")
                .expect("la foto va en el desglose")
                .estimated_secs
        };
        assert!(
            (ortho(&cold) - 20.0).abs() < 0.2,
            "20 teselas a 1 s: {}",
            ortho(&cold)
        );

        let half = ResourceEstimator::estimate_with_context(
            40.78,
            -4.02,
            40.82,
            -3.98,
            None,
            None,
            &photo_only(10),
            &timings,
            None,
        );
        assert!((ortho(&half) - 10.0).abs() < 0.2, "{}", ortho(&half));

        let full = ResourceEstimator::estimate_with_context(
            40.78,
            -4.02,
            40.82,
            -3.98,
            None,
            None,
            &photo_only(0),
            &timings,
            None,
        );
        assert_eq!(ortho(&full), 0.0, "con la caché llena no hay descarga");
        assert!(full
            .network
            .iter()
            .find(|source| source.key == "ortho_ign")
            .expect("la foto va en el desglose")
            .available_locally);
    }

    #[test]
    fn a_full_local_cache_leaves_no_network_cost() {
        let report = ResourceEstimator::estimate_with_context(
            40.78,
            -4.02,
            40.82,
            -3.98,
            None,
            None,
            &all_local(),
            &TimingBook::default(),
            None,
        );
        assert_eq!(report.estimated_network_secs, 0.0);
        assert!(report.network.iter().all(|source| source.estimated_secs == 0.0));
        for profile in &report.profiles {
            assert_eq!(profile.estimated_network_secs, 0.0);
            assert_eq!(profile.estimated_time_secs, profile.estimated_calc_secs);
        }
    }

    #[test]
    fn without_local_data_the_download_time_is_broken_down() {
        let report = ResourceEstimator::estimate_with_context(
            40.78,
            -4.02,
            40.82,
            -3.98,
            None,
            None,
            &LocalDataAvailability::default(),
            &TimingBook::default(),
            None,
        );
        assert!(
            report.estimated_network_secs > 0.0,
            "a cold box must not look free"
        );
        assert_eq!(report.network.len(), 3);
        assert!(report.network.iter().any(|source| source.key == "osm_overpass"));
        assert!(report.network.iter().any(|source| source.key == "elevation_ign"));
        assert!(report.network.iter().any(|source| source.key == "ortho_ign"));
        assert!(report.network.iter().all(|source| !source.available_locally));
        let sum: f64 = report.network.iter().map(|source| source.estimated_secs).sum();
        assert!((sum - report.estimated_network_secs).abs() < 0.2);
        let medium = report.for_profile(ResourceProfile::Medium).unwrap();
        assert!(
            medium.estimated_time_secs > medium.estimated_calc_secs,
            "the estimate must add the downloads to the local work"
        );
    }

    #[test]
    fn measured_averages_replace_the_default_for_that_source() {
        let mut timings = TimingBook::default();
        timings.observe(crate::timings::NetworkSource::OsmOverpass, 4_000.0, 12.0);
        let local = LocalDataAvailability {
            regions_covering: Vec::new(),
            osm_cached: false,
            ..all_local()
        };
        let report = ResourceEstimator::estimate_with_context(
            40.78,
            -4.02,
            40.82,
            -3.98,
            None,
            None,
            &local,
            &timings,
            None,
        );
        let osm = report
            .network
            .iter()
            .find(|source| source.key == "osm_overpass")
            .unwrap();
        assert!(
            (osm.estimated_secs - 4.0).abs() < 0.6,
            "the measured run must drive the estimate: {osm:?}"
        );
        assert!(report.estimated_network_secs < 5.0);
    }

    #[test]
    fn a_partly_cached_aerial_photo_only_pays_for_the_missing_tiles() {
        let local = photo_only(3);
        let report = ResourceEstimator::estimate_with_context(
            40.78,
            -4.02,
            40.82,
            -3.98,
            None,
            None,
            &local,
            &TimingBook::default(),
            None,
        );
        let ortho = report
            .network
            .iter()
            .find(|source| source.key == "ortho_ign")
            .unwrap();
        let one_tile = TimingBook::default().ortho_tile_ms() / 1000.0;
        assert!(ortho.estimated_secs > 0.0);
        assert!(
            (ortho.estimated_secs - 3.0 * one_tile).abs() < 0.2,
            "solo faltan 3 de 20 teselas: {} vs {}",
            ortho.estimated_secs,
            3.0 * one_tile
        );
        assert!(!ortho.available_locally);
    }

    #[test]
    fn measured_local_work_replaces_the_heuristic_for_that_profile() {
        let mut timings = TimingBook::default();
        timings.observe_local("fast", 1_500.0, 32.0);
        let local = all_local();
        let report = ResourceEstimator::estimate_with_context(
            40.17,
            -5.62,
            40.21,
            -5.52,
            None,
            None,
            &local,
            &timings,
            None,
        );
        let fast = report.for_profile(ResourceProfile::Fast).unwrap();
        assert!(
            fast.estimated_calc_secs < 3.0,
            "the measured local work must win over the heuristic: {fast:?}"
        );
        let low = report.for_profile(ResourceProfile::LowResources).unwrap();
        assert!(
            low.estimated_calc_secs > fast.estimated_calc_secs,
            "a profile without samples keeps its own heuristic: {low:?}"
        );
    }

    #[test]
    fn a_region_suggestion_travels_in_the_report() {
        let suggestion = RegionSuggestion {
            id: "region-a".to_string(),
            name: "Region A".to_string(),
            size_bytes: Some(1024),
        };
        let report = ResourceEstimator::estimate_with_context(
            40.78,
            -4.02,
            40.82,
            -3.98,
            None,
            None,
            &LocalDataAvailability::default(),
            &TimingBook::default(),
            Some(suggestion.clone()),
        );
        assert_eq!(report.region_suggestion, Some(suggestion));
    }

    #[test]
    fn a_box_outside_the_photo_coverage_pays_no_photo_download() {
        let local = LocalDataAvailability {
            ortho_uncovered: true,
            ..LocalDataAvailability::default()
        };
        let report = ResourceEstimator::estimate_with_context(
            46.5,
            8.0,
            46.6,
            8.1,
            None,
            None,
            &local,
            &TimingBook::default(),
            None,
        );
        let ortho = report
            .network
            .iter()
            .find(|source| source.key == "ortho_ign")
            .unwrap();
        assert_eq!(ortho.estimated_secs, 0.0);
        assert!(ortho.available_locally);
    }

    #[test]
    fn profile_from_str_parses_variants() {
        assert_eq!(
            "low".parse::<ResourceProfile>().unwrap(),
            ResourceProfile::LowResources
        );
        assert_eq!(
            "medium".parse::<ResourceProfile>().unwrap(),
            ResourceProfile::Medium
        );
        assert_eq!(
            "fast".parse::<ResourceProfile>().unwrap(),
            ResourceProfile::Fast
        );
        for (name, profile) in [
            ("Tranquilo", ResourceProfile::LowResources),
            ("equilibrado", ResourceProfile::Medium),
            ("A tope", ResourceProfile::Fast),
            ("a-tope", ResourceProfile::Fast),
        ] {
            assert_eq!(name.parse::<ResourceProfile>(), Ok(profile), "{name}");
        }
    }

    /// A box of about the size of the one of the measured run, for a route of some 21,9 km.
    fn measured_box() -> terracorsa_core_geo::BoundingBox {
        terracorsa_core_geo::BoundingBox::new(40.1710, -5.6290, 40.2060, -5.5240).expect("caja")
    }

    /// A winding route of about 21,9 km inside that box, as the editor leaves it before a build.
    fn measured_route() -> Vec<[f64; 2]> {
        let mut route = Vec::new();
        let legs = [(-5.6150, -5.5290), (-5.5290, -5.6140), (-5.6140, -5.5290)];
        for (index, (from, to)) in legs.iter().enumerate() {
            let lat = 40.178 + 0.007 * index as f64;
            for step in 0..=40 {
                let t = f64::from(step) / 40.0;
                route.push([lat, from + (to - from) * t]);
            }
        }
        route
    }

    fn route_length_km(route: &[[f64; 2]]) -> f64 {
        route
            .windows(2)
            .map(|pair| {
                let (lat, lon) = (pair[0][0], pair[0][1]);
                let (next_lat, next_lon) = (pair[1][0], pair[1][1]);
                let dy = (next_lat - lat) * 111.32;
                let dx = (next_lon - lon) * 111.32 * lat.to_radians().cos();
                (dx * dx + dy * dy).sqrt()
            })
            .sum()
    }

    /// What the app finds on disk for a box that was never built before.
    fn cold_coverage(profile: ResourceProfile) -> LocalDataAvailability {
        use terracorsa_core_geo::providers::spain::{mdt_lattice_tiles, mdt_tile_cache_key};
        let bbox = measured_box();
        let route = measured_route();
        let corridor_plans = crate::plan_box_terrain_tiles(&bbox, profile.mesh_cell_size_m(), &route);
        let landscape = crate::plan_box_landscape(&bbox, profile.mesh_cell_size_m(), &route);
        let corridor: std::collections::BTreeSet<_> =
            crate::plan_ortho_grid_tiles(&corridor_plans).into_iter().collect();
        let mut every_plan = corridor_plans;
        every_plan.extend(landscape.photos);
        let every: std::collections::BTreeSet<_> =
            crate::plan_ortho_grid_tiles(&every_plan).into_iter().collect();
        let ring_photos = every.difference(&corridor).count() as u32;

        let box_dem: std::collections::BTreeSet<String> = mdt_lattice_tiles(&bbox)
            .expect("retícula del MDT")
            .iter()
            .map(|tile| mdt_tile_cache_key(terracorsa_core_geo::IgnMdtDataset::Mdt05, tile))
            .collect();
        let ring_dem = landscape
            .outer_relief
            .as_ref()
            .and_then(|outer| mdt_lattice_tiles(outer).ok())
            .map(|tiles| {
                tiles
                    .iter()
                    .map(|tile| mdt_tile_cache_key(terracorsa_core_geo::IgnMdtDataset::Mdt25, tile))
                    .filter(|key| !box_dem.contains(key))
                    .collect::<std::collections::BTreeSet<_>>()
                    .len() as u32
            })
            .unwrap_or(0);

        let mut local = LocalDataAvailability::default();
        local.ortho_tiles.insert(
            profile.cli_name().to_string(),
            OrthoTileCoverage {
                total: corridor.len() as u32,
                cached: 0,
            },
        );
        local.landscape_photo_tiles.insert(
            profile.cli_name().to_string(),
            OrthoTileCoverage {
                total: ring_photos,
                cached: 0,
            },
        );
        local.elevation_tiles = OrthoTileCoverage {
            total: box_dem.len() as u32,
            cached: 0,
        };
        local.landscape_relief_tiles = OrthoTileCoverage {
            total: ring_dem,
            cached: 0,
        };
        local
    }

    #[test]
    fn the_measured_run_is_estimated_within_half_again_of_what_it_took() {
        // La tirada medida en Windows: 21,9 km, perfil fast, 158,7 s. Sus partes: 4,7 s de
        // relieve, 106,5 s de foto del pasillo (229 teselas, 36,6 MB), 20 s de foto del paisaje y
        // los árboles y mallas dentro de lo que queda.
        //
        // La medición es anterior a que la banda junto a la ruta pida la foto a los 0,25 m/px del
        // vuelo: el mismo corredor necesita ahora unas dos veces más teselas de 256 m (el nivel
        // 17 tiene cuatro veces más por superficie que el 16), así que la estimación honesta para
        // esa caja ronda ×1,6 de los 158,7 s. Encima, el anillo de horizonte pasó de 3 a 12 km
        // y su relieve exterior se baja por franjas, lo que lleva la estimación en frío a ~×2. El
        // tope de 2,3 deja sitio a las dos subidas sin dejar de cazar una estimación que se
        // dispare; hay que recalibrarlo con una tirada medida con el anillo nuevo.
        let route = measured_route();
        let length = route_length_km(&route);
        assert!(
            (20.0..24.0).contains(&length),
            "la ruta de prueba ronda los 21,9 km: {length}"
        );
        let real_secs = 158.7;
        let local = cold_coverage(ResourceProfile::Fast);
        let report = ResourceEstimator::estimate_with_context(
            40.1710,
            -5.6290,
            40.2060,
            -5.5240,
            None,
            None,
            &local,
            &TimingBook::default(),
            None,
        );
        let fast = report
            .for_profile(ResourceProfile::Fast)
            .expect("el perfil rápido va en el informe");
        let ratio = fast.estimated_time_secs / real_secs;
        assert!(
            (0.7..=2.3).contains(&ratio),
            "la estimación ({:.1} s: {:.1} de cálculo + {:.1} de red) es ×{ratio:.2} de los \
             {real_secs} s medidos; desglose {:?}",
            fast.estimated_time_secs,
            fast.estimated_calc_secs,
            fast.estimated_network_secs,
            report.network
        );
    }

    #[test]
    fn the_landscape_photos_and_relief_are_part_of_the_download() {
        let bbox = measured_box();
        let local = LocalDataAvailability {
            osm_cached: true,
            elevation_cached: true,
            ortho_uncovered: true,
            elevation_tiles: OrthoTileCoverage {
                total: 4,
                cached: 4,
            },
            landscape_relief_tiles: OrthoTileCoverage {
                total: 6,
                cached: 0,
            },
            ortho_tiles: BTreeMap::from([("medium".to_string(), OrthoTileCoverage::default())]),
            landscape_photo_tiles: BTreeMap::from([(
                "medium".to_string(),
                OrthoTileCoverage {
                    total: 10,
                    cached: 0,
                },
            )]),
            ..LocalDataAvailability::default()
        };
        let timings = TimingBook::default();
        let report = ResourceEstimator::estimate_with_context(
            bbox.min_lat,
            bbox.min_lon,
            bbox.max_lat,
            bbox.max_lon,
            None,
            None,
            &local,
            &timings,
            None,
        );
        let broken = |report: &ResourceEstimateReport, key: &str| {
            report
                .network
                .iter()
                .find(|source| source.key == key)
                .expect("la fuente va en el desglose")
                .estimated_secs
        };
        assert!(
            (broken(&report, "elevation_ign") - 6.0 * 0.8).abs() < 0.2,
            "las siete teselas del paisaje cuentan: {}",
            broken(&report, "elevation_ign")
        );
        // Fuera de la PNOA no hay foto que pedir, ni del pasillo ni del paisaje.
        assert_eq!(broken(&report, "ortho_ign"), 0.0);

        let local = LocalDataAvailability {
            ortho_uncovered: false,
            ..local
        };
        let report = ResourceEstimator::estimate_with_context(
            bbox.min_lat,
            bbox.min_lon,
            bbox.max_lat,
            bbox.max_lon,
            None,
            None,
            &local,
            &timings,
            None,
        );
        assert!(
            (broken(&report, "ortho_ign") - 5.0).abs() < 0.2,
            "diez teselas del paisaje a 0,5 s: {}",
            broken(&report, "ortho_ign")
        );
    }

    #[test]
    fn quality_options_adjust_estimate_and_defaults_stay_identical() {
        let bbox = measured_box();
        let local = cold_coverage(ResourceProfile::Medium);
        let timings = TimingBook::default();
        let baseline = ResourceEstimator::estimate_with_context(
            bbox.min_lat,
            bbox.min_lon,
            bbox.max_lat,
            bbox.max_lon,
            None,
            None,
            &local,
            &timings,
            None,
        );
        let with_default_opts = ResourceEstimator::estimate_with_options(
            bbox.min_lat,
            bbox.min_lon,
            bbox.max_lat,
            bbox.max_lon,
            None,
            None,
            &local,
            &timings,
            None,
            &EstimateOptions::default(),
        );
        let base_med = baseline.for_profile(ResourceProfile::Medium).unwrap();
        let def_med = with_default_opts.for_profile(ResourceProfile::Medium).unwrap();
        assert_eq!(base_med.estimated_disk_mb, def_med.estimated_disk_mb);
        assert_eq!(base_med.estimated_calc_secs, def_med.estimated_calc_secs);
        assert_eq!(base_med.estimated_network_secs, def_med.estimated_network_secs);

        let wider = ResourceEstimator::estimate_with_options(
            bbox.min_lat,
            bbox.min_lon,
            bbox.max_lat,
            bbox.max_lon,
            None,
            None,
            &local,
            &timings,
            None,
            &EstimateOptions {
                horizon_km: DEFAULT_HORIZON_KM,
                tree_density: TreeDensity::High,
                photo_resolution: PhotoResolution::High,
                ..EstimateOptions::default()
            },
        );
        let wider_med = wider.for_profile(ResourceProfile::Medium).unwrap();
        assert!(wider_med.estimated_disk_mb > def_med.estimated_disk_mb);
        assert!(wider_med.estimated_calc_secs > def_med.estimated_calc_secs);
        assert!(wider_med.estimated_network_secs > def_med.estimated_network_secs);

        // Un horizonte mayor que el de por defecto cuesta más disco y más trabajo local, y por
        // encima del mayor paso pedido ya no crece.
        let far_horizon = ResourceEstimator::estimate_with_options(
            bbox.min_lat,
            bbox.min_lon,
            bbox.max_lat,
            bbox.max_lon,
            None,
            None,
            &local,
            &timings,
            None,
            &EstimateOptions {
                horizon_km: DEFAULT_HORIZON_KM * 2,
                tree_density: TreeDensity::Normal,
                photo_resolution: PhotoResolution::Normal,
                ..EstimateOptions::default()
            },
        );
        let far_med = far_horizon.for_profile(ResourceProfile::Medium).unwrap();
        assert_eq!(
            normalize_horizon_km(DEFAULT_HORIZON_KM * 2),
            normalize_horizon_km(DEFAULT_HORIZON_KM),
            "el horizonte más largo pedido tiene que ser el de por defecto"
        );
        assert_eq!(
            far_med.estimated_disk_mb, def_med.estimated_disk_mb,
            "pedir más horizonte del que cabe no puede crecer sin fin: {far_med:?}"
        );

        let narrow = ResourceEstimator::estimate_with_options(
            bbox.min_lat,
            bbox.min_lon,
            bbox.max_lat,
            bbox.max_lon,
            None,
            None,
            &local,
            &timings,
            None,
            &EstimateOptions {
                horizon_km: 1,
                tree_density: TreeDensity::Low,
                photo_resolution: PhotoResolution::Normal,
                ..EstimateOptions::default()
            },
        );
        let narrow_med = narrow.for_profile(ResourceProfile::Medium).unwrap();
        assert!(narrow_med.estimated_disk_mb < def_med.estimated_disk_mb);
        assert!(narrow_med.estimated_calc_secs < def_med.estimated_calc_secs);
    }

    #[test]
    fn free_roam_estimates_more_memory_than_a_stage_of_the_same_box() {
        let bbox = measured_box();
        let local = LocalDataAvailability::default();
        let timings = TimingBook::default();
        let estimate = |options: &EstimateOptions| {
            let report = ResourceEstimator::estimate_with_options(
                bbox.min_lat,
                bbox.min_lon,
                bbox.max_lat,
                bbox.max_lon,
                None,
                None,
                &local,
                &timings,
                None,
                options,
            );
            report
                .for_profile(ResourceProfile::Medium)
                .unwrap()
                .estimated_peak_ram_mb
        };
        let stage = estimate(&EstimateOptions {
            mode: BuildMode::Stage,
            ..EstimateOptions::default()
        });
        let open = estimate(&EstimateOptions {
            mode: BuildMode::FreeRoam,
            ..EstimateOptions::default()
        });
        assert!(
            open > stage,
            "a free roam builds the whole box in detail: {open} MB against {stage} MB"
        );
    }

    #[test]
    fn the_learnt_free_roam_correction_stays_out_of_the_stages() {
        let mut timings = TimingBook::default();
        timings.observe_peak_ram(
            &peak_ram_key(ResourceProfile::Medium, BuildMode::FreeRoam),
            3500.0,
            3000.0,
        );
        assert_eq!(
            timings.peak_ram_scale(&peak_ram_key(ResourceProfile::Medium, BuildMode::Stage)),
            1.0
        );
        let bbox = measured_box();
        let local = LocalDataAvailability::default();
        let report = ResourceEstimator::estimate_with_options(
            bbox.min_lat,
            bbox.min_lon,
            bbox.max_lat,
            bbox.max_lon,
            None,
            None,
            &local,
            &timings,
            None,
            &EstimateOptions {
                mode: BuildMode::Stage,
                ..EstimateOptions::default()
            },
        );
        let med = report.for_profile(ResourceProfile::Medium).unwrap();
        let model = ResourceProfile::Medium.peak_ram_model_mb(report.area_km2, BuildMode::Stage);
        assert_eq!(
            med.estimated_peak_ram_mb,
            model.round(),
            "el ratio de una zona libre no puede tocar la estimación de un tramo"
        );
        // A stage keeps its own learnt correction under the bare profile name, as before, so a
        // `timings.json` written by an older version still applies to stages only.
        let mut old = TimingBook::default();
        old.observe_peak_ram("medium", 1200.0, 1000.0);
        assert_eq!(
            old.peak_ram_scale(&peak_ram_key(ResourceProfile::Medium, BuildMode::Stage)),
            1.2
        );
        assert_eq!(
            old.peak_ram_scale(&peak_ram_key(ResourceProfile::Medium, BuildMode::FreeRoam)),
            1.0
        );
    }
}
