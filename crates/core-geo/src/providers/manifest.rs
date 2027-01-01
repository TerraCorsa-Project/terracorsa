// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 TerraCorsa Contributors

//! Declarative TOML schema, validation, and loader for country/regional geospatial providers.

use std::collections::HashSet;
use std::fs;
use std::path::{Path, PathBuf};

use serde::{Deserialize, Serialize};

use crate::crs::NativeCrs;
use crate::error::{GeoError, Result};
use crate::types::BoundingBox;

/// Embedded built-in provider manifests compiled into the binary so `core-geo` works from any
/// working directory without external data files.
const BUILTIN_TOML_FILES: &[(&str, &str)] = &[
    ("es/ign.toml", include_str!("../../../../providers/es/ign.toml")),
    (
        "ch/swisstopo.toml",
        include_str!("../../../../providers/ch/swisstopo.toml"),
    ),
    ("nl/pdok.toml", include_str!("../../../../providers/nl/pdok.toml")),
    ("fr/ign.toml", include_str!("../../../../providers/fr/ign.toml")),
    ("at/austria.toml", include_str!("../../../../providers/at/austria.toml")),
    ("be/flanders.toml", include_str!("../../../../providers/be/flanders.toml")),
    ("cz/cuzk.toml", include_str!("../../../../providers/cz/cuzk.toml")),
    (
        "de/baden-wuerttemberg.toml",
        include_str!("../../../../providers/de/baden-wuerttemberg.toml"),
    ),
    ("de/bayern.toml", include_str!("../../../../providers/de/bayern.toml")),
    (
        "de/brandenburg.toml",
        include_str!("../../../../providers/de/brandenburg.toml"),
    ),
    ("de/hessen.toml", include_str!("../../../../providers/de/hessen.toml")),
    (
        "de/mecklenburg-vorpommern.toml",
        include_str!("../../../../providers/de/mecklenburg-vorpommern.toml"),
    ),
    (
        "de/niedersachsen.toml",
        include_str!("../../../../providers/de/niedersachsen.toml"),
    ),
    (
        "de/nordrhein-westfalen.toml",
        include_str!("../../../../providers/de/nordrhein-westfalen.toml"),
    ),
    (
        "de/rheinland-pfalz.toml",
        include_str!("../../../../providers/de/rheinland-pfalz.toml"),
    ),
    ("de/sachsen.toml", include_str!("../../../../providers/de/sachsen.toml")),
    (
        "de/thueringen.toml",
        include_str!("../../../../providers/de/thueringen.toml"),
    ),
    ("gb/england.toml", include_str!("../../../../providers/gb/england.toml")),
    ("gb/wales.toml", include_str!("../../../../providers/gb/wales.toml")),
    (
        "it/south-tyrol.toml",
        include_str!("../../../../providers/it/south-tyrol.toml"),
    ),
    (
        "no/kartverket.toml",
        include_str!("../../../../providers/no/kartverket.toml"),
    ),
    ("pl/gugik.toml", include_str!("../../../../providers/pl/gugik.toml")),
    ("pt/dgt.toml", include_str!("../../../../providers/pt/dgt.toml")),
    ("si/gurs.toml", include_str!("../../../../providers/si/gurs.toml")),
    ("us/usgs.toml", include_str!("../../../../providers/us/usgs.toml")),
    (
        "global/fallback.toml",
        include_str!("../../../../providers/global/fallback.toml"),
    ),
];

/// Declarative provider definition loaded from `providers/<country>/<provider>.toml`.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ProviderManifest {
    pub schema: u32,
    pub id: String,
    pub name: String,
    pub country: String,
    #[serde(default)]
    pub region_label: Option<String>,
    pub priority: u8,
    pub coverage: CoverageSpec,
    #[serde(default)]
    pub capability: Vec<CapabilitySpec>,
}

/// Geographic coverage area for a provider.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct CoverageSpec {
    pub kind: CoverageKind,
    #[serde(default)]
    pub iso: Option<String>,
    /// Primary bounding box `[min_lat, min_lon, max_lat, max_lon]`.
    #[serde(default)]
    pub bbox: Option<[f64; 4]>,
    /// Additional disjoint bounding boxes covered by this provider (e.g. islands).
    #[serde(default)]
    pub extra_bboxes: Vec<[f64; 4]>,
    /// Bounding boxes explicitly excluded from the primary envelope (e.g. neighbouring countries).
    #[serde(default)]
    pub exclude_bboxes: Vec<[f64; 4]>,
    /// Relative GeoJSON polygon path when `kind = "polygon"`.
    #[serde(default)]
    pub file: Option<String>,
    /// Inline `[lat, lon]` polygon ring when `kind = "polygon"`.
    #[serde(default)]
    pub polygon: Option<Vec<[f64; 2]>>,
    /// More inline rings for `kind = "polygon"`: the coverage is all of them together.
    #[serde(default)]
    pub extra_polygons: Vec<Vec<[f64; 2]>>,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum CoverageKind {
    Country,
    Bbox,
    Polygon,
    Global,
}

/// One geospatial data capability offered by a provider.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct CapabilitySpec {
    pub kind: CapabilityKind,
    pub protocol: ProtocolKind,
    pub url: String,
    #[serde(default)]
    pub layer: Option<String>,
    #[serde(default)]
    pub coverage_id: Option<String>,
    #[serde(default)]
    pub collection: Option<String>,
    #[serde(default)]
    pub asset_pattern: Option<String>,
    #[serde(default)]
    pub style: Option<String>,
    #[serde(default)]
    pub tile_matrix_set: Option<String>,
    #[serde(default)]
    pub tile_matrix_prefix: Option<String>,
    #[serde(default)]
    pub max_zoom: Option<u8>,
    #[serde(default)]
    pub min_zoom: Option<u8>,
    #[serde(default)]
    pub format: Option<String>,
    #[serde(default)]
    pub epsg: Vec<EpsgCode>,
    pub resolution_m: f64,
    #[serde(default)]
    pub max_size: Option<[u32; 2]>,
    #[serde(default)]
    pub requests_per_second: Option<f64>,
    #[serde(default)]
    pub concurrency: Option<u32>,
    #[serde(default)]
    pub max_attempts: Option<u32>,
    #[serde(default)]
    pub compose_round: Option<usize>,
    #[serde(default)]
    pub cache_tag: Option<String>,
    /// Elevation read tile by tile on a fixed lattice, each tile cached once.
    #[serde(default)]
    pub tiled: bool,
    /// Projected grid the files are cut on (`download`, `cog` and tiled `stac`), or the only one a
    /// tiled `wcs` 2.0.1 answers in.
    #[serde(default)]
    pub native_epsg: Option<u32>,
    /// Side of one file of a `download`, or of the blocks read out of a `cog` or `stac`.
    #[serde(default)]
    pub tile_size_m: Option<f64>,
    /// Side of the files of a `cog` whose address is a template; a whole number of blocks.
    #[serde(default)]
    pub file_size_m: Option<f64>,
    /// Height the service answers where it has no ground, when it does not mark it as no-data.
    #[serde(default)]
    pub empty_value: Option<f32>,
    /// A photo tile entirely white or black counts as missing: the service paints that outside
    /// its territory.
    #[serde(default)]
    pub blank_is_missing: bool,
    pub attribution: String,
    pub licence: LicenceSpec,
    pub checked: String,
    #[serde(default)]
    pub notes: Option<String>,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum CapabilityKind {
    Ortho,
    Elevation,
    Lidar,
    Landcover,
    Roads,
    Rail,
    Pois,
    Signs,
}

impl CapabilityKind {
    pub const fn label(self) -> &'static str {
        match self {
            Self::Ortho => "Orthophoto",
            Self::Elevation => "Elevation",
            Self::Lidar => "LiDAR",
            Self::Landcover => "Land cover",
            Self::Roads => "Roads",
            Self::Rail => "Rail",
            Self::Pois => "POIs",
            Self::Signs => "Signs",
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum ProtocolKind {
    Wms,
    Wmts,
    Wcs,
    Wfs,
    Xyz,
    Stac,
    Download,
    OgcApi,
    /// ArcGIS REST image service (`.../ImageServer`).
    Arcgis,
    /// Cloud-optimised GeoTIFF read by byte ranges.
    Cog,
}

/// EPSG identifier written either as an integer (`4326`) or string (`"CRS:84"`).
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(untagged)]
pub enum EpsgCode {
    Numeric(u32),
    Named(String),
}

impl EpsgCode {
    pub fn as_crs_string(&self) -> String {
        match self {
            Self::Numeric(code) => format!("EPSG:{code}"),
            Self::Named(s) => s.clone(),
        }
    }
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct LicenceSpec {
    pub id: String,
    pub url: String,
    pub redistributable: bool,
    pub commercial: bool,
    pub share_alike: bool,
}

impl ProviderManifest {
    /// Parses and validates a provider manifest from a TOML string.
    pub fn from_toml_str(toml_str: &str) -> Result<Self> {
        let manifest: Self = toml::from_str(toml_str)
            .map_err(|e| GeoError::ParseError(format!("invalid provider TOML: {e}")))?;
        manifest.validate(None)?;
        Ok(manifest)
    }

    /// Reads, parses, and validates a provider manifest from a TOML file on disk.
    pub fn from_toml_file(path: &Path) -> Result<Self> {
        let raw = fs::read_to_string(path).map_err(|e| {
            GeoError::ParseError(format!(
                "could not read provider file '{}': {e}",
                path.display()
            ))
        })?;
        let manifest: Self = toml::from_str(&raw).map_err(|e| {
            GeoError::ParseError(format!(
                "malformed provider TOML '{}': {e}",
                path.display()
            ))
        })?;
        manifest.validate(path.parent())?;
        Ok(manifest)
    }

    /// Validates schema version, identifiers, coverage, capabilities, and licence fields.
    pub fn validate(&self, base_dir: Option<&Path>) -> Result<()> {
        if self.schema != 1 {
            return Err(GeoError::ParseError(format!(
                "provider '{}': unsupported schema {} (expected 1)",
                self.id, self.schema
            )));
        }
        if !is_valid_provider_id(&self.id) {
            return Err(GeoError::ParseError(format!(
                "invalid provider id '{}': must be non-empty lowercase ASCII [a-z0-9-_]",
                self.id
            )));
        }
        if self.name.trim().is_empty() {
            return Err(GeoError::ParseError(format!(
                "provider '{}': 'name' must not be empty",
                self.id
            )));
        }
        if self.country.trim().is_empty() {
            return Err(GeoError::ParseError(format!(
                "provider '{}': 'country' must not be empty",
                self.id
            )));
        }
        if self.capability.is_empty() {
            return Err(GeoError::ParseError(format!(
                "provider '{}': must define at least one [[capability]]",
                self.id
            )));
        }

        self.coverage.validate(&self.id, base_dir)?;
        for (idx, cap) in self.capability.iter().enumerate() {
            cap.validate(&self.id, idx)?;
        }
        Ok(())
    }

    /// Human-readable region label, falling back to `country`.
    pub fn effective_region_label(&self) -> &str {
        self.region_label
            .as_deref()
            .filter(|s| !s.trim().is_empty())
            .unwrap_or(&self.country)
    }

    /// Returns the first capability matching `kind`.
    pub fn capability(&self, kind: CapabilityKind) -> Option<&CapabilitySpec> {
        self.capability.iter().find(|c| c.kind == kind)
    }

    /// Returns all capabilities matching `kind`.
    pub fn capabilities(&self, kind: CapabilityKind) -> Vec<&CapabilitySpec> {
        self.capability.iter().filter(|c| c.kind == kind).collect()
    }
}

impl CoverageSpec {
    pub fn validate(&self, provider_id: &str, base_dir: Option<&Path>) -> Result<()> {
        match self.kind {
            CoverageKind::Country => {
                if self.iso.as_deref().is_none_or(|s| s.trim().is_empty()) {
                    return Err(GeoError::ParseError(format!(
                        "provider '{provider_id}': coverage.kind = 'country' requires 'iso'"
                    )));
                }
                if self.bbox.is_none() && self.extra_bboxes.is_empty() {
                    return Err(GeoError::ParseError(format!(
                        "provider '{provider_id}': coverage.kind = 'country' requires 'bbox'"
                    )));
                }
            }
            CoverageKind::Bbox => {
                if self.bbox.is_none() {
                    return Err(GeoError::ParseError(format!(
                        "provider '{provider_id}': coverage.kind = 'bbox' requires 'bbox'"
                    )));
                }
            }
            CoverageKind::Polygon => {
                let has_inline = self.polygon.as_ref().is_some_and(|p| p.len() >= 3);
                let has_file = self.file.as_deref().is_some_and(|f| !f.trim().is_empty());
                if !has_inline && !has_file {
                    return Err(GeoError::ParseError(format!(
                        "provider '{provider_id}': coverage.kind = 'polygon' requires 'file' or inline 'polygon' (>= 3 points)"
                    )));
                }
                if let (Some(file), Some(dir)) = (self.file.as_deref(), base_dir) {
                    let path = dir.join(file);
                    if !path.is_file() {
                        return Err(GeoError::ParseError(format!(
                            "provider '{provider_id}': coverage file '{}' does not exist",
                            path.display()
                        )));
                    }
                }
            }
            CoverageKind::Global => {}
        }

        if let Some(b) = self.bbox {
            validate_bbox_array(provider_id, "bbox", b)?;
        }
        for (i, b) in self.extra_bboxes.iter().enumerate() {
            validate_bbox_array(provider_id, &format!("extra_bboxes[{i}]"), *b)?;
        }
        for (i, b) in self.exclude_bboxes.iter().enumerate() {
            validate_bbox_array(provider_id, &format!("exclude_bboxes[{i}]"), *b)?;
        }
        Ok(())
    }

    /// Returns `true` if the center of `bbox` falls within this coverage specification.
    pub fn supports_bbox(&self, bbox: &BoundingBox) -> bool {
        let (clat, clon) = bbox.center();
        self.contains_point(clat, clon)
    }

    /// Returns `true` if `(lat, lon)` falls inside this coverage area and outside exclusions.
    pub fn contains_point(&self, lat: f64, lon: f64) -> bool {
        if self
            .exclude_bboxes
            .iter()
            .any(|b| point_in_bbox(lat, lon, *b))
        {
            return false;
        }
        match self.kind {
            CoverageKind::Global => {
                if let Some(b) = self.bbox {
                    point_in_bbox(lat, lon, b)
                } else {
                    (-85.0..=85.0).contains(&lat) && (-180.0..=180.0).contains(&lon)
                }
            }
            CoverageKind::Country | CoverageKind::Bbox => {
                let in_main = self.bbox.is_some_and(|b| point_in_bbox(lat, lon, b));
                let in_extra = self
                    .extra_bboxes
                    .iter()
                    .any(|b| point_in_bbox(lat, lon, *b));
                in_main || in_extra
            }
            CoverageKind::Polygon => {
                if let Some(ring) = &self.polygon {
                    point_in_ring(lat, lon, ring)
                        || self.extra_polygons.iter().any(|ring| point_in_ring(lat, lon, ring))
                } else {
                    self.bbox.is_some_and(|b| point_in_bbox(lat, lon, b))
                }
            }
        }
    }
}

impl CapabilitySpec {
    pub fn validate(&self, provider_id: &str, index: usize) -> Result<()> {
        if !is_valid_http_url(&self.url) {
            return Err(GeoError::ParseError(format!(
                "provider '{provider_id}' capability[{index}]: invalid url '{}'",
                self.url
            )));
        }
        if !self.resolution_m.is_finite() || self.resolution_m <= 0.0 {
            return Err(GeoError::ParseError(format!(
                "provider '{provider_id}' capability[{index}]: resolution_m must be > 0"
            )));
        }
        if let Some([w, h]) = self.max_size {
            if w == 0 || h == 0 {
                return Err(GeoError::ParseError(format!(
                    "provider '{provider_id}' capability[{index}]: max_size dimensions must be > 0"
                )));
            }
        }
        if let Some(rps) = self.requests_per_second {
            if !rps.is_finite() || rps <= 0.0 {
                return Err(GeoError::ParseError(format!(
                    "provider '{provider_id}' capability[{index}]: requests_per_second must be > 0"
                )));
            }
        }
        if let Some(conc) = self.concurrency {
            if conc == 0 {
                return Err(GeoError::ParseError(format!(
                    "provider '{provider_id}' capability[{index}]: concurrency must be > 0"
                )));
            }
        }
        if let Some(attempts) = self.max_attempts {
            if attempts == 0 {
                return Err(GeoError::ParseError(format!(
                    "provider '{provider_id}' capability[{index}]: max_attempts must be > 0"
                )));
            }
        }
        if let Some(round) = self.compose_round {
            if round == 0 {
                return Err(GeoError::ParseError(format!(
                    "provider '{provider_id}' capability[{index}]: compose_round must be > 0"
                )));
            }
        }
        if self.attribution.trim().is_empty() {
            return Err(GeoError::ParseError(format!(
                "provider '{provider_id}' capability[{index}]: attribution must not be empty"
            )));
        }
        if self.licence.id.trim().is_empty() {
            return Err(GeoError::ParseError(format!(
                "provider '{provider_id}' capability[{index}]: licence.id must not be empty"
            )));
        }
        if !is_valid_http_url(&self.licence.url) {
            return Err(GeoError::ParseError(format!(
                "provider '{provider_id}' capability[{index}]: invalid licence.url '{}'",
                self.licence.url
            )));
        }
        if !is_valid_iso_date(&self.checked) {
            return Err(GeoError::ParseError(format!(
                "provider '{provider_id}' capability[{index}]: invalid 'checked' date '{}' (expected YYYY-MM-DD)",
                self.checked
            )));
        }

        match self.protocol {
            ProtocolKind::Wms => {
                if self.layer.as_deref().is_none_or(|s| s.trim().is_empty()) {
                    return Err(GeoError::ParseError(format!(
                        "provider '{provider_id}' capability[{index}]: WMS requires 'layer'"
                    )));
                }
            }
            ProtocolKind::Wmts => {
                if self.layer.as_deref().is_none_or(|s| s.trim().is_empty()) {
                    return Err(GeoError::ParseError(format!(
                        "provider '{provider_id}' capability[{index}]: WMTS requires 'layer'"
                    )));
                }
                if self
                    .tile_matrix_set
                    .as_deref()
                    .is_none_or(|s| s.trim().is_empty())
                {
                    return Err(GeoError::ParseError(format!(
                        "provider '{provider_id}' capability[{index}]: WMTS requires 'tile_matrix_set'"
                    )));
                }
            }
            ProtocolKind::Wcs => {
                if self
                    .coverage_id
                    .as_deref()
                    .is_none_or(|s| s.trim().is_empty())
                {
                    return Err(GeoError::ParseError(format!(
                        "provider '{provider_id}' capability[{index}]: WCS requires 'coverage_id'"
                    )));
                }
            }
            ProtocolKind::Stac | ProtocolKind::OgcApi => {
                if self
                    .collection
                    .as_deref()
                    .is_none_or(|s| s.trim().is_empty())
                    && !self.url.contains("/collections/")
                {
                    return Err(GeoError::ParseError(format!(
                        "provider '{provider_id}' capability[{index}]: STAC/OGC API requires 'collection' or a /collections/<id> URL"
                    )));
                }
            }
            ProtocolKind::Wfs
            | ProtocolKind::Xyz
            | ProtocolKind::Download
            | ProtocolKind::Arcgis
            | ProtocolKind::Cog => {}
        }
        if self.tiled {
            let files = matches!(
                self.protocol,
                ProtocolKind::Download | ProtocolKind::Cog | ProtocolKind::Stac
            );
            let native = self.native_epsg.is_some();
            if (files && !native) || (self.protocol == ProtocolKind::Arcgis && native) {
                return Err(GeoError::ParseError(format!(
                    "provider '{provider_id}' capability[{index}]: tiled files need 'native_epsg' and an image server must not have it"
                )));
            }
            if self.native_epsg.is_some_and(|code| NativeCrs::from_epsg(code).is_none()) {
                return Err(GeoError::ParseError(format!(
                    "provider '{provider_id}' capability[{index}]: unsupported native_epsg"
                )));
            }
            if self.protocol == ProtocolKind::Download && self.tile_size_m.is_none() {
                return Err(GeoError::ParseError(format!(
                    "provider '{provider_id}' capability[{index}]: tiled download needs 'tile_size_m'"
                )));
            }
        }
        if self.protocol == ProtocolKind::Cog && self.url.contains('{') {
            let whole = self.tile_size_m.zip(self.file_size_m).is_some_and(|(block, file)| {
                file >= block && (file / block).fract() == 0.0
            });
            if !whole {
                return Err(GeoError::ParseError(format!(
                    "provider '{provider_id}' capability[{index}]: a COG template needs 'file_size_m', a whole number of 'tile_size_m'"
                )));
            }
        }
        if self.tile_size_m.is_some_and(|m| !m.is_finite() || m < 100.0) {
            return Err(GeoError::ParseError(format!(
                "provider '{provider_id}' capability[{index}]: tile_size_m must be at least 100"
            )));
        }

        Ok(())
    }

    /// Whether the relief may be asked for tens of kilometres around the stage, for the horizon.
    /// Not from files of a kilometre or five a side: that is gigabytes for hills seen from afar.
    pub fn serves_wide_area(&self) -> bool {
        !(self.tiled && matches!(self.protocol, ProtocolKind::Download | ProtocolKind::Stac))
    }

    /// Effective cache tag for this capability, falling back to `provider_id` with `-` -> `_`.
    pub fn effective_cache_tag(&self, provider_id: &str) -> String {
        self.cache_tag
            .as_deref()
            .filter(|s| !s.trim().is_empty())
            .map(str::to_string)
            .unwrap_or_else(|| provider_id.replace('-', "_"))
    }
}

/// Loads all embedded built-in provider manifests, sorted by descending priority.
pub fn load_builtin_manifests() -> Result<Vec<ProviderManifest>> {
    let mut manifests = Vec::with_capacity(BUILTIN_TOML_FILES.len());
    let mut seen_ids = HashSet::new();
    for (name, content) in BUILTIN_TOML_FILES {
        let manifest = ProviderManifest::from_toml_str(content).map_err(|e| {
            GeoError::ParseError(format!("built-in provider '{name}': {e}"))
        })?;
        if !seen_ids.insert(manifest.id.clone()) {
            return Err(GeoError::ParseError(format!(
                "duplicate built-in provider id '{}'",
                manifest.id
            )));
        }
        manifests.push(manifest);
    }
    manifests.sort_by(|a, b| b.priority.cmp(&a.priority).then_with(|| a.id.cmp(&b.id)));
    Ok(manifests)
}

/// Recursively loads and validates every `*.toml` file under `dir` (skipping files starting with
/// `_`, such as `_template.toml`), checking for unique `id`s and sorting by descending priority.
pub fn load_manifests_from_dir(dir: &Path) -> Result<Vec<ProviderManifest>> {
    let mut paths = Vec::new();
    collect_toml_paths(dir, &mut paths)?;
    paths.sort();

    let mut manifests = Vec::with_capacity(paths.len());
    let mut seen_ids = HashSet::new();
    for path in paths {
        let manifest = ProviderManifest::from_toml_file(&path)?;
        if !seen_ids.insert(manifest.id.clone()) {
            return Err(GeoError::ParseError(format!(
                "duplicate provider id '{}' in '{}'",
                manifest.id,
                path.display()
            )));
        }
        manifests.push(manifest);
    }
    manifests.sort_by(|a, b| b.priority.cmp(&a.priority).then_with(|| a.id.cmp(&b.id)));
    Ok(manifests)
}

fn collect_toml_paths(dir: &Path, out: &mut Vec<PathBuf>) -> Result<()> {
    let entries = fs::read_dir(dir).map_err(|e| {
        GeoError::ParseError(format!(
            "cannot list provider directory '{}': {e}",
            dir.display()
        ))
    })?;
    for entry in entries {
        let entry = entry.map_err(|e| {
            GeoError::ParseError(format!(
                "cannot read provider directory entry in '{}': {e}",
                dir.display()
            ))
        })?;
        let path = entry.path();
        if path.is_dir() {
            collect_toml_paths(&path, out)?;
        } else if path.extension().and_then(|e| e.to_str()) == Some("toml") {
            let file_name = path.file_name().and_then(|n| n.to_str()).unwrap_or("");
            if !file_name.starts_with('_') {
                out.push(path);
            }
        }
    }
    Ok(())
}

fn is_valid_provider_id(id: &str) -> bool {
    !id.is_empty()
        && id
            .bytes()
            .all(|b| b.is_ascii_lowercase() || b.is_ascii_digit() || b == b'-' || b == b'_')
}

fn is_valid_http_url(url: &str) -> bool {
    let trimmed = url.trim();
    (trimmed.starts_with("https://") || trimmed.starts_with("http://")) && trimmed.len() > 10
}

fn is_valid_iso_date(date: &str) -> bool {
    let bytes = date.as_bytes();
    if bytes.len() != 10 || bytes[4] != b'-' || bytes[7] != b'-' {
        return false;
    }
    let Ok(year) = date[0..4].parse::<u32>() else {
        return false;
    };
    let Ok(month) = date[5..7].parse::<u32>() else {
        return false;
    };
    let Ok(day) = date[8..10].parse::<u32>() else {
        return false;
    };
    if year < 2000 || !(1..=12).contains(&month) || day == 0 {
        return false;
    }
    let max_day = match month {
        1 | 3 | 5 | 7 | 8 | 10 | 12 => 31,
        4 | 6 | 9 | 11 => 30,
        2 => {
            if (year % 4 == 0 && year % 100 != 0) || year % 400 == 0 {
                29
            } else {
                28
            }
        }
        _ => return false,
    };
    day <= max_day
}

fn validate_bbox_array(provider_id: &str, label: &str, bbox: [f64; 4]) -> Result<()> {
    let [min_lat, min_lon, max_lat, max_lon] = bbox;
    if !bbox.iter().all(|v| v.is_finite()) {
        return Err(GeoError::ParseError(format!(
            "provider '{provider_id}': coverage.{label} contains non-finite coordinate"
        )));
    }
    if !(-90.0..=90.0).contains(&min_lat)
        || !(-90.0..=90.0).contains(&max_lat)
        || !(-180.0..=180.0).contains(&min_lon)
        || !(-180.0..=180.0).contains(&max_lon)
        || min_lat >= max_lat
        || min_lon >= max_lon
    {
        return Err(GeoError::ParseError(format!(
            "provider '{provider_id}': invalid coverage.{label} {bbox:?}"
        )));
    }
    Ok(())
}

fn point_in_bbox(lat: f64, lon: f64, bbox: [f64; 4]) -> bool {
    (bbox[0]..=bbox[2]).contains(&lat) && (bbox[1]..=bbox[3]).contains(&lon)
}

fn point_in_ring(lat: f64, lon: f64, ring: &[[f64; 2]]) -> bool {
    if ring.len() < 3 {
        return false;
    }
    let mut inside = false;
    let mut j = ring.len() - 1;
    for i in 0..ring.len() {
        let (yi, xi) = (ring[i][0], ring[i][1]);
        let (yj, xj) = (ring[j][0], ring[j][1]);
        let intersects = ((yi > lat) != (yj > lat))
            && (lon < (xj - xi) * (lat - yi) / (yj - yi + f64::EPSILON) + xi);
        if intersects {
            inside = !inside;
        }
        j = i;
    }
    inside
}
