// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 TerraCorsa Contributors

//! Geofabrik region catalog: index download/refresh, bounding-box lookup and on-demand sizes.
//!
//! The index (`index-v1.json`) is a GeoJSON feature collection with one feature per extract.
//! Regions nest (continent → country → state), so a bounding box can be contained by several of
//! them; the smallest one wins.

use std::collections::HashMap;
use std::fs;
use std::path::{Path, PathBuf};
use std::time::{Duration, SystemTime, UNIX_EPOCH};

use serde::{Deserialize, Serialize};

use crate::error::{GeoError, Result};
use crate::providers::cache::{default_geo_cache_dir, write_file_atomic};
use crate::square::Squared;
use crate::providers::http::{HttpMethod, HttpTransport};
use crate::types::BoundingBox;

/// Public Geofabrik index listing every extract with its outline.
pub const GEOFABRIK_INDEX_URL: &str = "https://download.geofabrik.de/index-v1.json";
/// How long a cached catalog index stays valid.
pub const CATALOG_MAX_AGE: Duration = Duration::from_secs(7 * 24 * 60 * 60);

/// A closed ring of `[lon, lat]` vertices, as GeoJSON stores them.
pub type RegionRing = Vec<[f64; 2]>;

/// One polygon: the first ring is the outline, any further rings are holes.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct RegionPolygon {
    pub rings: Vec<RegionRing>,
}

impl RegionPolygon {
    /// Planar area in square degrees, holes subtracted.
    pub fn area_deg2(&self) -> f64 {
        let mut area = self.rings.first().map(|ring| ring_area_deg2(ring)).unwrap_or(0.0);
        for hole in self.rings.iter().skip(1) {
            area -= ring_area_deg2(hole);
        }
        area.max(0.0)
    }

    fn bounds(&self) -> Option<[f64; 4]> {
        self.rings.first().map(|ring| ring_bounds(ring))
    }

    /// True when `point` lies strictly inside the outline and outside every hole.
    fn contains_point_strictly(&self, point: [f64; 2]) -> bool {
        let Some(outer) = self.rings.first() else {
            return false;
        };
        if point_in_ring(outer, point) != PointInRing::Inside {
            return false;
        }
        !self.rings.iter().skip(1).any(|hole| {
            matches!(
                point_in_ring(hole, point),
                PointInRing::Inside | PointInRing::Boundary
            )
        })
    }

    /// True when `point` lies inside the outline (boundary included) and outside every hole.
    fn contains_point(&self, point: [f64; 2]) -> bool {
        let Some(outer) = self.rings.first() else {
            return false;
        };
        if matches!(point_in_ring(outer, point), PointInRing::Outside) {
            return false;
        }
        !self.rings.iter().skip(1).any(|hole| {
            matches!(
                point_in_ring(hole, point),
                PointInRing::Inside | PointInRing::Boundary
            )
        })
    }

    /// True when any ring segment crosses the open interior of `bbox`.
    fn crosses_bbox(&self, bbox: &BoundingBox) -> bool {
        self.rings.iter().any(|ring| {
            let n = ring.len();
            (0..n).any(|i| {
                segment_crosses_open_rect(
                    ring[i],
                    ring[(i + 1) % n],
                    bbox.min_lon,
                    bbox.min_lat,
                    bbox.max_lon,
                    bbox.max_lat,
                )
            })
        })
    }
}

/// Outline(s) of a Geofabrik extract (`Polygon` or `MultiPolygon`).
#[derive(Debug, Clone, PartialEq, Default, Serialize, Deserialize)]
pub struct RegionGeometry {
    pub polygons: Vec<RegionPolygon>,
}

impl RegionGeometry {
    /// Planar area in square degrees, summed over polygons.
    pub fn area_deg2(&self) -> f64 {
        self.polygons.iter().map(RegionPolygon::area_deg2).sum()
    }

    /// True when `bbox` lies entirely inside one polygon (corners inside, no outline crossing it).
    pub fn contains_bbox(&self, bbox: &BoundingBox) -> bool {
        let corners = [
            [bbox.min_lon, bbox.min_lat],
            [bbox.max_lon, bbox.min_lat],
            [bbox.max_lon, bbox.max_lat],
            [bbox.min_lon, bbox.max_lat],
        ];
        self.polygons.iter().any(|polygon| {
            corners
                .iter()
                .all(|&corner| polygon.contains_point_strictly(corner))
                && !polygon.crosses_bbox(bbox)
        })
    }

    /// True when the box and the outline overlap in more than a shared edge or corner.
    ///
    /// This is what a box that crosses a regional frontier needs: neither region contains it, but
    /// both cover a part of it.
    pub fn intersects_bbox(&self, bbox: &BoundingBox) -> bool {
        if self.contains_bbox(bbox) {
            return true;
        }
        let corners = [
            [bbox.min_lon, bbox.min_lat],
            [bbox.max_lon, bbox.min_lat],
            [bbox.max_lon, bbox.max_lat],
            [bbox.min_lon, bbox.max_lat],
        ];
        self.polygons.iter().any(|polygon| {
            corners.iter().any(|&corner| polygon.contains_point(corner))
                || polygon.crosses_bbox(bbox)
                || polygon.rings.first().is_some_and(|ring| {
                    ring.iter().any(|&[lon, lat]| {
                        lon > bbox.min_lon
                            && lon < bbox.max_lon
                            && lat > bbox.min_lat
                            && lat < bbox.max_lat
                    })
                })
        })
    }

    /// Geographic bounds as `[min_lon, min_lat, max_lon, max_lat]`.
    pub fn bounds(&self) -> Option<[f64; 4]> {
        let mut out: Option<[f64; 4]> = None;
        for polygon in &self.polygons {
            let Some(bounds) = polygon.bounds() else {
                continue;
            };
            out = Some(match out {
                Some(cur) => [
                    cur[0].min(bounds[0]),
                    cur[1].min(bounds[1]),
                    cur[2].max(bounds[2]),
                    cur[3].max(bounds[3]),
                ],
                None => bounds,
            });
        }
        out
    }
}

/// One Geofabrik extract as described by the index.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct RegionInfo {
    pub id: String,
    #[serde(default)]
    pub parent: Option<String>,
    pub name: String,
    pub pbf_url: String,
    #[serde(default)]
    pub updates_url: Option<String>,
    #[serde(default)]
    pub geometry: RegionGeometry,
}

impl RegionInfo {
    /// Parent id, when this region hangs from a bigger one in the Geofabrik tree.
    pub fn parent(&self) -> Option<&str> {
        self.parent.as_deref().filter(|parent| !parent.trim().is_empty())
    }
}

/// What the user could download to cover a bounding box without a network connection.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct RegionSuggestion {
    pub id: String,
    pub name: String,
    pub size_bytes: Option<u64>,
}

impl RegionSuggestion {
    pub fn new(region: &RegionInfo, size_bytes: Option<u64>) -> Self {
        Self {
            id: region.id.clone(),
            name: region.name.clone(),
            size_bytes,
        }
    }

    /// Human size with the same units Geofabrik quotes (MiB labelled MB).
    pub fn human_size(&self) -> Option<String> {
        self.size_bytes.map(human_bytes)
    }

    /// Sentence shown to the user, including the exact command that fixes it.
    pub fn describe(&self) -> String {
        let size = self
            .human_size()
            .map(|size| format!(" ({size})"))
            .unwrap_or_default();
        format!(
            "No hay datos de OSM para esta zona. Está en {}{size}: descárgala con \
             `terracorsa regions download {}`",
            self.name, self.id
        )
    }
}

/// Formats a byte count the way Geofabrik quotes extract sizes ("92 MB", "13,9 MB", "1,4 GB").
pub fn human_bytes(bytes: u64) -> String {
    const MIB: f64 = 1_048_576.0;
    let mib = bytes as f64 / MIB;
    let decimal = |value: f64, unit: &str| format!("{value:.1} {unit}").replace('.', ",");
    if mib >= 1024.0 {
        decimal(mib / 1024.0, "GB")
    } else if mib >= 20.0 {
        format!("{} MB", mib as u64)
    } else {
        decimal(mib, "MB")
    }
}

#[derive(Debug, Deserialize)]
struct IndexDocument {
    #[serde(default)]
    features: Vec<IndexFeature>,
}

#[derive(Debug, Deserialize)]
struct IndexFeature {
    properties: IndexProperties,
    #[serde(default)]
    geometry: Option<IndexGeometry>,
}

#[derive(Debug, Deserialize)]
struct IndexProperties {
    id: String,
    #[serde(default)]
    parent: String,
    #[serde(default)]
    name: String,
    #[serde(default)]
    urls: IndexUrls,
}

#[derive(Debug, Default, Deserialize)]
struct IndexUrls {
    #[serde(default)]
    pbf: String,
    #[serde(default)]
    updates: Option<String>,
}

#[derive(Debug, Deserialize)]
#[serde(tag = "type")]
enum IndexGeometry {
    Polygon {
        coordinates: Vec<Vec<[f64; 2]>>,
    },
    MultiPolygon {
        coordinates: Vec<Vec<Vec<[f64; 2]>>>,
    },
    #[serde(other)]
    Unsupported,
}

impl IndexGeometry {
    fn into_geometry(self) -> RegionGeometry {
        match self {
            IndexGeometry::Polygon { coordinates } => RegionGeometry {
                polygons: vec![RegionPolygon { rings: coordinates }],
            },
            IndexGeometry::MultiPolygon { coordinates } => RegionGeometry {
                polygons: coordinates
                    .into_iter()
                    .map(|rings| RegionPolygon { rings })
                    .collect(),
            },
            IndexGeometry::Unsupported => RegionGeometry::default(),
        }
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
struct SizeEntry {
    url: String,
    bytes: u64,
    checked_unix: u64,
}

#[derive(Debug, Default, Serialize, Deserialize)]
struct SizeIndex {
    #[serde(default)]
    regions: HashMap<String, SizeEntry>,
}

/// Cached Geofabrik catalog rooted at `<cache>/regions/`.
#[derive(Debug, Clone)]
pub struct RegionCatalog {
    dir: PathBuf,
    regions: Vec<RegionInfo>,
    sizes: HashMap<String, SizeEntry>,
    loaded: bool,
}

impl Default for RegionCatalog {
    fn default() -> Self {
        Self::new(default_geo_cache_dir())
    }
}

impl RegionCatalog {
    /// Builds a catalog rooted at `cache_dir` (the general TerraCorsa cache, not the regions dir).
    pub fn new(cache_dir: impl Into<PathBuf>) -> Self {
        Self {
            dir: cache_dir.into().join("regions"),
            regions: Vec::new(),
            sizes: HashMap::new(),
            loaded: false,
        }
    }

    /// Directory holding `index-v1.json`, per-region folders and the size cache.
    pub fn dir(&self) -> &Path {
        &self.dir
    }

    pub fn index_path(&self) -> PathBuf {
        self.dir.join("index-v1.json")
    }

    fn sizes_path(&self) -> PathBuf {
        self.dir.join("sizes.json")
    }

    pub fn regions(&self) -> &[RegionInfo] {
        &self.regions
    }

    pub fn get(&self, id: &str) -> Option<&RegionInfo> {
        self.regions.iter().find(|region| region.id == id)
    }

    /// Direct children of `parent`, sorted by name.
    pub fn children(&self, parent: &str) -> Vec<&RegionInfo> {
        let mut children: Vec<&RegionInfo> = self
            .regions
            .iter()
            .filter(|region| region.parent() == Some(parent))
            .collect();
        children.sort_by(|a, b| a.name.cmp(&b.name));
        children
    }

    /// Smallest region whose outline contains the whole bounding box.
    pub fn region_for_bbox(&self, bbox: &BoundingBox) -> Option<&RegionInfo> {
        self.regions
            .iter()
            .filter(|region| region.geometry.contains_bbox(bbox))
            .min_by(|a, b| {
                a.geometry
                    .area_deg2()
                    .partial_cmp(&b.geometry.area_deg2())
                    .unwrap_or(std::cmp::Ordering::Equal)
                    // Stable tie-break so equal outlines always pick the same id.
                    .then_with(|| b.id.cmp(&a.id))
            })
    }

    /// Leaf regions (no children in the catalog) that cover some part of `bbox`.
    ///
    /// A box that crosses a frontier needs both sides: asking for the smallest region that
    /// contains the whole box would fall back to the country and propose a 1.4 GB download.
    /// When no leaf overlaps the box, the smallest containing region is returned instead.
    pub fn regions_for_bbox(&self, bbox: &BoundingBox) -> Vec<&RegionInfo> {
        let mut leaves: Vec<&RegionInfo> = self
            .regions
            .iter()
            .filter(|region| !region.geometry.polygons.is_empty())
            .filter(|region| self.children(&region.id).is_empty())
            .filter(|region| region.geometry.intersects_bbox(bbox))
            .collect();
        if leaves.is_empty() {
            return self.region_for_bbox(bbox).into_iter().collect();
        }
        leaves.sort_by(|a, b| {
            a.geometry
                .area_deg2()
                .partial_cmp(&b.geometry.area_deg2())
                .unwrap_or(std::cmp::Ordering::Equal)
                .then_with(|| a.id.cmp(&b.id))
        });
        leaves
    }

    /// Reads the cached index and size table. Returns `true` when a cached index was found.
    pub fn load(&mut self) -> Result<bool> {
        self.load_sizes();
        let path = self.index_path();
        let Ok(raw) = fs::read_to_string(&path) else {
            self.loaded = false;
            return Ok(false);
        };
        self.regions = Self::parse_index(&raw)?;
        self.loaded = true;
        Ok(true)
    }

    /// True when the cached index is missing or older than [`CATALOG_MAX_AGE`].
    pub fn needs_refresh(&self) -> bool {
        self.needs_refresh_with_age(CATALOG_MAX_AGE)
    }

    pub fn needs_refresh_with_age(&self, max_age: Duration) -> bool {
        let Ok(meta) = fs::metadata(self.index_path()) else {
            return true;
        };
        let Ok(modified) = meta.modified() else {
            return true;
        };
        SystemTime::now()
            .duration_since(modified)
            .map(|age| age > max_age)
            .unwrap_or(true)
    }

    /// Loads the cached index, downloading it first when missing or stale.
    pub fn load_or_refresh(&mut self, transport: &dyn HttpTransport) -> Result<()> {
        let found = self.load()?;
        if found && !self.needs_refresh() {
            return Ok(());
        }
        self.refresh(transport)
    }

    /// Downloads `index-v1.json`, validates it and replaces the cached copy atomically.
    pub fn refresh(&mut self, transport: &dyn HttpTransport) -> Result<()> {
        let response = transport.request(HttpMethod::Get, GEOFABRIK_INDEX_URL, None, &[])?;
        if !(200..300).contains(&response.status) {
            return Err(GeoError::HttpError {
                status: Some(response.status),
                url: GEOFABRIK_INDEX_URL.to_string(),
                message: "the Geofabrik index could not be downloaded".to_string(),
            });
        }
        let raw = String::from_utf8(response.body).map_err(|e| {
            GeoError::ParseError(format!("Geofabrik index is not valid UTF-8: {e}"))
        })?;
        // Parse before replacing the cached file so a truncated download never overwrites it.
        let regions = Self::parse_index(&raw)?;
        write_file_atomic(&self.dir, &self.index_path(), raw.as_bytes())?;
        self.regions = regions;
        self.loaded = true;
        Ok(())
    }

    /// Parses an `index-v1.json` document into regions, skipping features without a `.pbf` URL.
    pub fn parse_index(raw: &str) -> Result<Vec<RegionInfo>> {
        let document: IndexDocument = serde_json::from_str(raw)?;
        let mut regions = Vec::with_capacity(document.features.len());
        for feature in document.features {
            if feature.properties.urls.pbf.trim().is_empty() {
                continue;
            }
            regions.push(RegionInfo {
                id: feature.properties.id,
                parent: Some(feature.properties.parent).filter(|parent| !parent.trim().is_empty()),
                name: feature.properties.name,
                pbf_url: feature.properties.urls.pbf,
                updates_url: feature.properties.urls.updates,
                geometry: feature
                    .geometry
                    .map(IndexGeometry::into_geometry)
                    .unwrap_or_default(),
            });
        }
        regions.sort_by(|a, b| a.id.cmp(&b.id));
        Ok(regions)
    }

    fn load_sizes(&mut self) {
        self.sizes = fs::read_to_string(self.sizes_path())
            .ok()
            .and_then(|raw| serde_json::from_str::<SizeIndex>(&raw).ok())
            .map(|index| index.regions)
            .unwrap_or_default();
    }

    fn save_sizes(&self) -> Result<()> {
        let index = SizeIndex {
            regions: self.sizes.clone(),
        };
        let raw = serde_json::to_vec(&index)?;
        write_file_atomic(&self.dir, &self.sizes_path(), &raw)
    }

    /// Size in bytes previously discovered with a `HEAD` request, if any.
    pub fn size_bytes(&self, id: &str) -> Option<u64> {
        self.sizes.get(id).map(|entry| entry.bytes)
    }

    /// Caches a `.pbf` size measured elsewhere (the desktop app does the `HEAD` itself so the
    /// catalog lock is not held during a network round-trip). Persists `sizes.json`.
    pub fn record_size(&mut self, id: &str, bytes: u64) -> Result<()> {
        let url = self
            .get(id)
            .map(|region| region.pbf_url.clone())
            .unwrap_or_default();
        self.sizes.insert(
            id.to_string(),
            SizeEntry {
                url,
                bytes,
                checked_unix: unix_now_secs(),
            },
        );
        self.save_sizes()
    }

    /// Asks the server for the `.pbf` size (`HEAD`) and caches it for later listings.
    pub fn refresh_size(&mut self, id: &str, transport: &dyn HttpTransport) -> Result<Option<u64>> {
        let Some(region) = self.get(id) else {
            return Err(GeoError::UnsupportedRegion(format!(
                "unknown Geofabrik region '{id}'"
            )));
        };
        let url = region.pbf_url.clone();
        let response = transport.request(HttpMethod::Head, &url, None, &[])?;
        if !(200..300).contains(&response.status) {
            return Err(GeoError::HttpError {
                status: Some(response.status),
                url,
                message: "HEAD request for the region size failed".to_string(),
            });
        }
        let Some(bytes) = response
            .header("content-length")
            .and_then(|value| value.trim().parse::<u64>().ok())
        else {
            return Ok(None);
        };
        self.record_size(id, bytes)?;
        Ok(Some(bytes))
    }
}

fn unix_now_secs() -> u64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map(|elapsed| elapsed.as_secs())
        .unwrap_or(0)
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum PointInRing {
    Inside,
    Boundary,
    Outside,
}

fn ring_area_deg2(ring: &[[f64; 2]]) -> f64 {
    if ring.len() < 3 {
        return 0.0;
    }
    let mut sum = 0.0;
    for i in 0..ring.len() {
        let a = ring[i];
        let b = ring[(i + 1) % ring.len()];
        sum += a[0] * b[1] - b[0] * a[1];
    }
    (sum / 2.0).abs()
}

fn ring_bounds(ring: &[[f64; 2]]) -> [f64; 4] {
    let mut bounds = [f64::INFINITY, f64::INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY];
    for point in ring {
        bounds[0] = bounds[0].min(point[0]);
        bounds[1] = bounds[1].min(point[1]);
        bounds[2] = bounds[2].max(point[0]);
        bounds[3] = bounds[3].max(point[1]);
    }
    bounds
}

/// Ray-casting point-in-ring test (`[lon, lat]`), reporting points on the ring as boundary.
fn point_in_ring(ring: &[[f64; 2]], point: [f64; 2]) -> PointInRing {
    if ring.len() < 3 {
        return PointInRing::Outside;
    }
    // Quick reject outside the ring's own bounds keeps border lookups cheap for big outlines.
    let bounds = ring_bounds(ring);
    if point[0] < bounds[0] || point[0] > bounds[2] || point[1] < bounds[1] || point[1] > bounds[3]
    {
        return PointInRing::Outside;
    }

    let mut inside = false;
    let n = ring.len();
    for i in 0..n {
        let a = ring[i];
        let b = ring[(i + 1) % n];
        if point_on_segment(point, a, b) {
            return PointInRing::Boundary;
        }
        let straddles = (a[1] > point[1]) != (b[1] > point[1]);
        if straddles {
            let x_at_y = a[0] + (point[1] - a[1]) * (b[0] - a[0]) / (b[1] - a[1]);
            if x_at_y > point[0] {
                inside = !inside;
            }
        }
    }
    if inside {
        PointInRing::Inside
    } else {
        PointInRing::Outside
    }
}

fn point_on_segment(point: [f64; 2], a: [f64; 2], b: [f64; 2]) -> bool {
    const EPSILON: f64 = 1e-12;
    let len_sq = (b[0] - a[0]).squared() + (b[1] - a[1]).squared();
    // GeoJSON rings repeat the first vertex at the end; that zero-length segment is not a frontier.
    if len_sq <= EPSILON {
        return false;
    }
    let cross = (b[0] - a[0]) * (point[1] - a[1]) - (b[1] - a[1]) * (point[0] - a[0]);
    if cross.abs() > EPSILON {
        return false;
    }
    let dot = (point[0] - a[0]) * (b[0] - a[0]) + (point[1] - a[1]) * (b[1] - a[1]);
    dot >= -EPSILON && dot <= len_sq + EPSILON
}

/// Liang–Barsky clipping: true when the segment has points strictly inside the rectangle.
fn segment_crosses_open_rect(
    a: [f64; 2],
    b: [f64; 2],
    min_x: f64,
    min_y: f64,
    max_x: f64,
    max_y: f64,
) -> bool {
    let dx = b[0] - a[0];
    let dy = b[1] - a[1];
    let mut t0 = 0.0_f64;
    let mut t1 = 1.0_f64;
    for (p, q) in [
        (-dx, a[0] - min_x),
        (dx, max_x - a[0]),
        (-dy, a[1] - min_y),
        (dy, max_y - a[1]),
    ] {
        if p == 0.0 {
            if q < 0.0 {
                return false;
            }
            continue;
        }
        let r = q / p;
        if p < 0.0 {
            if r > t1 {
                return false;
            }
            if r > t0 {
                t0 = r;
            }
        } else {
            if r < t0 {
                return false;
            }
            if r < t1 {
                t1 = r;
            }
        }
    }
    if t1 <= t0 {
        return false;
    }
    // Touching a corner or running along an edge is not a crossing: check the midpoint strictly.
    let mid = 0.5 * (t0 + t1);
    let x = a[0] + mid * dx;
    let y = a[1] + mid * dy;
    x > min_x && x < max_x && y > min_y && y < max_y
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::providers::http::MockHttpTransport;

    fn index_json() -> String {
        // "spain" spans lon -10..5, lat 35..44; "andalucia" is a smaller box inside it.
        r#"{
          "type": "FeatureCollection",
          "features": [
            {
              "type": "Feature",
              "properties": {"id": "spain", "parent": "", "name": "Spain",
                             "urls": {"pbf": "https://example.org/spain-latest.osm.pbf"}},
              "geometry": {"type": "Polygon", "coordinates": [
                [[-10.0, 35.0], [5.0, 35.0], [5.0, 44.0], [-10.0, 44.0], [-10.0, 35.0]]
              ]}
            },
            {
              "type": "Feature",
              "properties": {"id": "andalucia", "parent": "spain",
                             "name": "Andalucía",
                             "urls": {"pbf": "https://example.org/andalucia-latest.osm.pbf",
                                      "updates": "https://example.org/andalucia-updates"}},
              "geometry": {"type": "Polygon", "coordinates": [
                [[-7.5, 36.0], [-1.6, 36.0], [-1.6, 38.0], [-7.5, 38.0], [-7.5, 36.0]]
              ]}
            },
            {
              "type": "Feature",
              "properties": {"id": "extremadura", "parent": "spain", "name": "Extremadura",
                             "urls": {"pbf": "https://example.org/extremadura-latest.osm.pbf"}},
              "geometry": {"type": "Polygon", "coordinates": [
                [[-7.5, 38.0], [-4.6, 38.0], [-4.6, 40.5], [-7.5, 40.5], [-7.5, 38.0]]
              ]}
            },
            {
              "type": "Feature",
              "properties": {"id": "no-pbf", "parent": "spain", "name": "No PBF",
                             "urls": {}},
              "geometry": null
            }
          ]
        }"#
        .to_string()
    }

    fn catalog() -> RegionCatalog {
        RegionCatalog {
            dir: std::env::temp_dir().join("tc_catalog_tests_unused"),
            regions: RegionCatalog::parse_index(&index_json()).unwrap(),
            sizes: HashMap::new(),
            loaded: true,
        }
    }

    fn bbox(min_lat: f64, min_lon: f64, max_lat: f64, max_lon: f64) -> BoundingBox {
        BoundingBox::new(min_lat, min_lon, max_lat, max_lon).unwrap()
    }

    #[test]
    fn index_parses_ids_urls_and_skips_features_without_pbf() {
        let regions = RegionCatalog::parse_index(&index_json()).unwrap();
        assert_eq!(
            regions.iter().map(|r| r.id.as_str()).collect::<Vec<_>>(),
            vec!["andalucia", "extremadura", "spain"]
        );
        let andalucia = regions.iter().find(|r| r.id == "andalucia").unwrap();
        assert_eq!(andalucia.parent(), Some("spain"));
        assert_eq!(andalucia.pbf_url, "https://example.org/andalucia-latest.osm.pbf");
        assert_eq!(
            andalucia.updates_url.as_deref(),
            Some("https://example.org/andalucia-updates")
        );
        assert!(regions.iter().all(|r| r.id != "no-pbf"));
    }

    #[test]
    fn bbox_inside_a_child_picks_the_smallest_region() {
        let catalog = catalog();
        let region = catalog
            .region_for_bbox(&bbox(37.18, -4.55, 37.20, -4.52))
            .expect("bbox is inside Andalucía");
        assert_eq!(region.id, "andalucia");
    }

    #[test]
    fn bbox_straddling_two_children_rises_to_the_parent() {
        let catalog = catalog();
        // This box crosses the Andalucía / Extremadura frontier (lat 38.0).
        let region = catalog
            .region_for_bbox(&bbox(37.9, -6.2, 38.1, -5.8))
            .expect("both children fail, the country contains it");
        assert_eq!(region.id, "spain");
    }

    #[test]
    fn bbox_straddling_two_children_suggests_both_leaf_regions() {
        let catalog = catalog();
        let regions = catalog.regions_for_bbox(&bbox(37.9, -6.2, 38.1, -5.8));
        assert_eq!(
            regions
                .iter()
                .map(|region| region.id.as_str())
                .collect::<Vec<_>>(),
            vec!["extremadura", "andalucia"]
        );
    }

    #[test]
    fn bbox_inside_one_child_suggests_only_that_leaf_region() {
        let catalog = catalog();
        let regions = catalog.regions_for_bbox(&bbox(37.18, -4.55, 37.20, -4.52));
        assert_eq!(regions.len(), 1);
        assert_eq!(regions[0].id, "andalucia");
    }

    #[test]
    fn bbox_outside_every_region_is_none() {
        let catalog = catalog();
        assert!(catalog
            .region_for_bbox(&bbox(50.0, 10.0, 50.2, 10.2))
            .is_none());
    }

    #[test]
    fn multipolygon_outlines_are_supported() {
        let json = r#"{"features":[{"properties":{"id":"islas","name":"Islas","urls":{"pbf":"https://e/x.pbf"}},
          "geometry":{"type":"MultiPolygon","coordinates":[
            [[[0.0,0.0],[1.0,0.0],[1.0,1.0],[0.0,1.0],[0.0,0.0]]],
            [[[10.0,10.0],[11.0,10.0],[11.0,11.0],[10.0,11.0],[10.0,10.0]]]
          ]}}]}"#;
        let catalog = RegionCatalog {
            dir: std::env::temp_dir(),
            regions: RegionCatalog::parse_index(json).unwrap(),
            sizes: HashMap::new(),
            loaded: true,
        };
        let region = catalog.get("islas").unwrap();
        assert_eq!(region.geometry.polygons.len(), 2);
        assert_eq!(
            catalog.region_for_bbox(&bbox(0.2, 0.2, 0.8, 0.8)).map(|r| r.id.as_str()),
            Some("islas")
        );
        assert!(catalog
            .region_for_bbox(&bbox(20.0, 20.0, 20.5, 20.5))
            .is_none());
    }

    #[test]
    fn size_is_fetched_with_head_once_and_cached_on_disk() {
        let dir = tempfile::tempdir().unwrap();
        let mut catalog = RegionCatalog::new(dir.path());
        catalog.regions = RegionCatalog::parse_index(&index_json()).unwrap();
        let transport = MockHttpTransport::new();
        transport.push_response_with_headers(
            "https://example.org/andalucia-latest.osm.pbf",
            200,
            Vec::new(),
            &[("Content-Length", "48203117")],
        );

        assert_eq!(catalog.refresh_size("andalucia", &transport).unwrap(), Some(48203117));
        assert_eq!(catalog.size_bytes("andalucia"), Some(48203117));
        assert_eq!(
            transport.recorded_requests()[0].method,
            HttpMethod::Head
        );

        // A brand-new catalog reads the size table from disk without asking again.
        let reloaded = RegionCatalog::new(dir.path());
        let mut reloaded = reloaded;
        reloaded.load().unwrap();
        assert_eq!(reloaded.size_bytes("andalucia"), Some(48203117));
        assert_eq!(transport.recorded_requests().len(), 1);
    }

    #[test]
    fn stale_or_missing_index_needs_refresh_and_refresh_parses_it() {
        let dir = tempfile::tempdir().unwrap();
        let mut catalog = RegionCatalog::new(dir.path());
        assert!(catalog.needs_refresh());
        assert!(!catalog.load().unwrap());

        let transport = MockHttpTransport::new();
        transport.push_response(GEOFABRIK_INDEX_URL, 200, index_json());
        catalog.load_or_refresh(&transport).unwrap();

        assert!(catalog.get("andalucia").is_some());
        assert!(!catalog.needs_refresh());
        assert!(catalog.index_path().exists());
    }

    #[test]
    fn refresh_keeps_the_cached_index_when_the_payload_is_corrupt() {
        let dir = tempfile::tempdir().unwrap();
        let mut catalog = RegionCatalog::new(dir.path());
        let transport = MockHttpTransport::new();
        transport.push_response(GEOFABRIK_INDEX_URL, 200, "<html>oops</html>");
        assert!(catalog.refresh(&transport).is_err());
        assert!(!catalog.index_path().exists());
    }
}
