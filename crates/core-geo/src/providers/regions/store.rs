// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 TerraCorsa Contributors

//! On-disk layout of a downloaded region: `state.json`, the `.pbf` extract, and the grid cells
//! produced by the one-off chunking pass. Queries read only the cells a bounding box touches.

use std::collections::{HashMap, HashSet};
use std::fs;
use std::io::{Read, Write};
use std::path::{Path, PathBuf};
use std::time::{SystemTime, UNIX_EPOCH};

use flate2::read::GzDecoder;
use flate2::write::GzEncoder;
use flate2::Compression;
use serde::{Deserialize, Serialize};

use crate::error::{GeoError, Result};
use crate::proj::LocalProjection;
use crate::providers::cache::{default_geo_cache_dir, FetchOutcome};
use crate::providers::osm::{outline_centroid, parse_overpass_json, settlement_area_tags};
use crate::providers::regions::catalog::RegionInfo;
use crate::types::{BoundingBox, OsmData, OsmNode, PlaceArea};

/// Fixed grid cell size in degrees (~5.5 km north-south).
pub const CELL_SIZE_DEG: f64 = 0.05;

/// Only one chunking pass at a time: the passes share `<region>/cells.tmp` and the swap of the
/// final folder, so overlapping ones would mix cells of two filters.
static CHUNK_LOCK: std::sync::Mutex<()> = std::sync::Mutex::new(());

/// Node `highway` values TerraCorsa needs from both Overpass and offline regions.
pub const INTERESTING_NODE_HIGHWAYS: &[&str] =
    &["street_lamp", "traffic_signals", "crossing", "give_way"];

/// Version of the filter that decides what a chunked region keeps: the Overpass query in
/// [`crate::providers::osm::OverpassClient::build_query`] plus [`way_is_interesting`] and
/// [`node_is_interesting`]. Bump it whenever any of them starts or stops keeping something, so a
/// region chunked with the old filter is reported as stale instead of silently missing data.
pub const REGION_FILTER_VERSION: u32 = 7;

/// Fingerprint of the filter at [`REGION_FILTER_VERSION`]. `region_filter_signature_matches_filter`
/// fails when the query or the filters change without bumping the version, and prints the value to
/// store here.
pub const REGION_FILTER_SIGNATURE: &str = "d639cb48df926547c379df0301c05ce5";

/// Tags the fingerprint probes so a change to [`way_is_interesting`] or [`node_is_interesting`]
/// alone (without a matching change to the Overpass query) is still noticed.
const WAY_FILTER_SAMPLES: &[(&str, &str)] = &[
    ("highway", "residential"),
    ("building", "yes"),
    ("historic", "castle"),
    ("waterway", "stream"),
    ("landuse", "forest"),
    ("natural", "tree"),
    ("leisure", "park"),
    ("leisure", "pitch"),
    ("amenity", "parking"),
    ("amenity", "cafe"),
    ("place", "square"),
    ("place", "village"),
    ("place", "city"),
    ("area:highway", "pedestrian"),
    ("area:highway", "service"),
    ("barrier", "wall"),
    ("barrier", "city_wall"),
    ("man_made", "tower"),
];

const NODE_FILTER_SAMPLES: &[(&str, &str)] = &[
    ("traffic_sign", "stop"),
    ("highway", "street_lamp"),
    ("highway", "traffic_signals"),
    ("highway", "crossing"),
    ("highway", "give_way"),
    ("highway", "residential"),
    ("natural", "tree"),
    ("amenity", "bench"),
    ("place", "village"),
];

/// Everything the chunk filter is made of, as stable text: the Overpass query for a canonical box
/// and how each sample tag is classified by the two chunk filters.
pub fn filter_definition_text() -> String {
    let bbox = BoundingBox::new(0.0, 0.0, 1.0, 1.0).expect("canonical filter bbox");
    let mut text = crate::providers::osm::OverpassClient::build_query(&bbox);
    text.push('\n');
    text.push_str(&INTERESTING_NODE_HIGHWAYS.join("|"));
    for sample in WAY_FILTER_SAMPLES.iter().chain(NODE_FILTER_SAMPLES.iter()) {
        let tags: HashMap<String, String> = std::iter::once(*sample)
            .map(|(key, value)| (key.to_string(), value.to_string()))
            .collect();
        text.push('\n');
        text.push_str(&format!(
            "{key}={value}|way={way}|node={node}",
            key = sample.0,
            value = sample.1,
            way = way_is_interesting(&tags),
            node = node_is_interesting(&tags)
        ));
    }
    text
}

/// MD5 of [`filter_definition_text`], stored in `state.json` next to [`REGION_FILTER_VERSION`].
pub fn region_filter_signature() -> String {
    use md5::{Digest, Md5};
    format!("{:x}", Md5::digest(filter_definition_text().as_bytes()))
}

/// Download state of a region folder.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum RegionStatus {
    Downloading,
    /// The extract is there and its cells are being rebuilt with the current filter.
    Chunking,
    Ready,
    Error,
}

/// Contents of `<cache>/regions/<id>/state.json`.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct RegionState {
    pub id: String,
    pub status: RegionStatus,
    #[serde(default)]
    pub data_date: Option<String>,
    #[serde(default)]
    pub md5: Option<String>,
    #[serde(default)]
    pub size_bytes: Option<u64>,
    /// Unix timestamp of the completed download.
    #[serde(default)]
    pub downloaded_at_unix: Option<u64>,
    #[serde(default)]
    pub error: Option<String>,
    /// Notes of the last download that do not stop it (an extract Geofabrik publishes without a
    /// `.md5`, for instance). The app writes them to the log.
    #[serde(default)]
    pub warnings: Vec<String>,
    #[serde(default)]
    pub cells: usize,
    #[serde(default)]
    pub cells_bytes: u64,
    /// [`REGION_FILTER_VERSION`] the cells were built with. Older `state.json` files have no field,
    /// so `0` means "chunked before the filter was versioned".
    #[serde(default)]
    pub filter_version: u32,
    /// Fingerprint of that filter, to tell a real version bump from an edited one.
    #[serde(default)]
    pub filter_signature: Option<String>,
}

impl RegionState {
    pub fn downloading(id: &str) -> Self {
        Self {
            id: id.to_string(),
            status: RegionStatus::Downloading,
            data_date: None,
            md5: None,
            size_bytes: None,
            downloaded_at_unix: None,
            error: None,
            warnings: Vec::new(),
            cells: 0,
            cells_bytes: 0,
            filter_version: 0,
            filter_signature: None,
        }
    }

    pub fn is_ready(&self) -> bool {
        self.status == RegionStatus::Ready
    }

    /// True when the cells were produced by an older chunk filter, so the region may be missing
    /// data the current query keeps. The fix is chunking the extract again, not downloading it.
    pub fn is_chunk_filter_stale(&self) -> bool {
        self.filter_version < REGION_FILTER_VERSION
    }

    /// Download date as `YYYY-MM-DD` (UTC).
    pub fn downloaded_on(&self) -> Option<String> {
        self.downloaded_at_unix.map(format_unix_date)
    }
}

/// Grid cell coordinates: `x = floor(lon / cell_size)`, `y = floor(lat / cell_size)`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct CellId {
    pub x: i32,
    pub y: i32,
}

impl CellId {
    pub fn of_point(lon: f64, lat: f64, cell_size_deg: f64) -> Self {
        Self {
            x: (lon / cell_size_deg).floor() as i32,
            y: (lat / cell_size_deg).floor() as i32,
        }
    }

    /// Every cell the box touches (both ends inclusive).
    pub fn for_bbox(bbox: &BoundingBox, cell_size_deg: f64) -> Vec<CellId> {
        let min_x = (bbox.min_lon / cell_size_deg).floor() as i32;
        let max_x = (bbox.max_lon / cell_size_deg).floor() as i32;
        let min_y = (bbox.min_lat / cell_size_deg).floor() as i32;
        let max_y = (bbox.max_lat / cell_size_deg).floor() as i32;
        let mut cells = Vec::with_capacity(((max_x - min_x + 1) * (max_y - min_y + 1)) as usize);
        for y in min_y..=max_y {
            for x in min_x..=max_x {
                cells.push(Self { x, y });
            }
        }
        cells
    }

    pub fn file_name(&self) -> String {
        format!("{}_{}.json.gz", self.x, self.y)
    }
}

/// Cell grid parameters used by one chunking pass.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ChunkOptions {
    pub cell_size_deg: f64,
}

impl Default for ChunkOptions {
    fn default() -> Self {
        Self {
            cell_size_deg: CELL_SIZE_DEG,
        }
    }
}

/// Summary of a chunking pass.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, Default)]
pub struct ChunkStats {
    pub cells: usize,
    pub ways: usize,
    pub nodes: usize,
    pub bytes: u64,
}

#[derive(Debug, Serialize, Deserialize)]
struct CellManifest {
    cell_size_deg: f64,
    cell_count: usize,
    #[serde(default)]
    data_date: Option<String>,
}

/// Persistent, offline-queryable region store rooted at `<cache>/regions/`.
#[derive(Debug, Clone)]
pub struct RegionStore {
    root: PathBuf,
}

impl Default for RegionStore {
    fn default() -> Self {
        Self::from_cache_dir(default_geo_cache_dir())
    }
}

impl RegionStore {
    /// `root` is the regions directory itself (`<cache>/regions`).
    pub fn new(root: impl Into<PathBuf>) -> Self {
        Self { root: root.into() }
    }

    /// Builds the store from the general TerraCorsa cache directory.
    pub fn from_cache_dir(cache_dir: impl Into<PathBuf>) -> Self {
        Self::new(cache_dir.into().join("regions"))
    }

    pub fn root(&self) -> &Path {
        &self.root
    }

    pub fn region_dir(&self, id: &str) -> PathBuf {
        self.root.join(id)
    }

    pub fn pbf_path(&self, id: &str) -> PathBuf {
        self.region_dir(id).join(format!("{id}-latest.osm.pbf"))
    }

    pub fn part_path(&self, id: &str) -> PathBuf {
        self.region_dir(id).join(format!("{id}-latest.osm.pbf.part"))
    }

    pub fn cells_dir(&self, id: &str) -> PathBuf {
        self.region_dir(id).join("cells")
    }

    fn cells_tmp_dir(&self, id: &str) -> PathBuf {
        self.region_dir(id).join("cells.tmp")
    }

    /// Cells of the previous filter while the new ones are being put in place.
    fn cells_old_dir(&self, id: &str) -> PathBuf {
        self.region_dir(id).join("cells.old")
    }

    pub fn state_path(&self, id: &str) -> PathBuf {
        self.region_dir(id).join("state.json")
    }

    pub fn region_json_path(&self, id: &str) -> PathBuf {
        self.region_dir(id).join("region.json")
    }

    /// Persists the catalog entry (id, name and outline) next to the data so lookups work offline.
    pub fn write_region_meta(&self, region: &RegionInfo) -> Result<()> {
        let dir = self.region_dir(&region.id);
        fs::create_dir_all(&dir)?;
        let raw = serde_json::to_vec_pretty(region)?;
        let target = self.region_json_path(&region.id);
        write_atomic(&dir, &target, &raw)
    }

    pub fn read_region_meta(&self, id: &str) -> Option<RegionInfo> {
        let raw = fs::read_to_string(self.region_json_path(id)).ok()?;
        serde_json::from_str(&raw).ok()
    }

    pub fn read_state(&self, id: &str) -> Option<RegionState> {
        let raw = fs::read_to_string(self.state_path(id)).ok()?;
        serde_json::from_str(&raw).ok()
    }

    pub fn write_state(&self, state: &RegionState) -> Result<()> {
        let dir = self.region_dir(&state.id);
        fs::create_dir_all(&dir)?;
        let raw = serde_json::to_vec_pretty(state)?;
        write_atomic(&dir, &self.state_path(&state.id), &raw)
    }

    /// Region ids present on disk (a `region.json` exists).
    pub fn installed_ids(&self) -> Vec<String> {
        let Ok(entries) = fs::read_dir(&self.root) else {
            return Vec::new();
        };
        let mut ids: Vec<String> = entries
            .filter_map(|entry| entry.ok())
            .filter(|entry| entry.path().is_dir())
            .filter_map(|entry| entry.file_name().into_string().ok())
            .filter(|id| self.region_json_path(id).exists())
            .collect();
        ids.sort();
        ids
    }

    /// Every downloaded region with its state, sorted by id.
    pub fn ready_regions(&self) -> Vec<(RegionInfo, RegionState)> {
        self.installed_ids()
            .into_iter()
            .filter_map(|id| {
                let state = self.read_state(&id)?;
                let meta = self.read_region_meta(&id)?;
                state.is_ready().then_some((meta, state))
            })
            .collect()
    }

    /// Smallest downloaded region containing `bbox` whose cells are already chunked.
    pub fn region_covering(&self, bbox: &BoundingBox) -> Option<(RegionInfo, RegionState)> {
        self.ready_regions()
            .into_iter()
            .filter(|(meta, _)| {
                meta.geometry.contains_bbox(bbox)
                    && self.cells_dir(&meta.id).join("manifest.json").exists()
            })
            .min_by(|(a, _), (b, _)| {
                a.geometry
                    .area_deg2()
                    .partial_cmp(&b.geometry.area_deg2())
                    .unwrap_or(std::cmp::Ordering::Equal)
                    .then_with(|| b.id.cmp(&a.id))
            })
    }

    /// Every downloaded and chunked region that covers some part of `bbox`, smallest first.
    ///
    /// A box that crosses a frontier is covered by two neighbours, and neither one contains the
    /// whole box. This returns both so the caller can read them as a single source; ancestors that
    /// are also installed are dropped, because a child already brings the same data.
    pub fn regions_covering(&self, bbox: &BoundingBox) -> Vec<(RegionInfo, RegionState)> {
        let ready: Vec<(RegionInfo, RegionState)> = self
            .ready_regions()
            .into_iter()
            .filter(|(meta, _)| self.cells_dir(&meta.id).join("manifest.json").exists())
            .filter(|(meta, _)| meta.geometry.intersects_bbox(bbox))
            .collect();
        if ready.is_empty() {
            return Vec::new();
        }
        let ids: HashSet<String> = ready.iter().map(|(meta, _)| meta.id.clone()).collect();
        let parents: HashMap<String, Option<String>> = ready
            .iter()
            .map(|(meta, _)| (meta.id.clone(), meta.parent().map(str::to_string)))
            .collect();
        let holds_ancestor = |ancestor: &str, id: &str| {
            let mut parent = parents.get(id).cloned().flatten();
            while let Some(current) = parent {
                if current == ancestor {
                    return true;
                }
                parent = parents.get(&current).cloned().flatten();
            }
            false
        };
        let mut selected: Vec<(RegionInfo, RegionState)> = ready
            .into_iter()
            .filter(|(meta, _)| {
                // Keep the child and drop any installed ancestor: the child's extract has the
                // same data with a smaller footprint.
                !ids.iter()
                    .any(|other| other != &meta.id && holds_ancestor(&meta.id, other))
            })
            .collect();
        selected.sort_by(|(a, _), (b, _)| {
            a.geometry
                .area_deg2()
                .partial_cmp(&b.geometry.area_deg2())
                .unwrap_or(std::cmp::Ordering::Equal)
                .then_with(|| a.id.cmp(&b.id))
        });
        selected
    }

    /// Chunks `pbf` into `<id>/cells/`, replacing any previous cells atomically.
    ///
    /// Two passes keep memory bounded: first the ways and tagged nodes, then the coordinates of
    /// the nodes those ways use. Measured peak on a regional extract of about 100 MB
    /// is ~1.1 GB. A country-sized extract (Spain is 1.4 GB) would need the coordinate map to
    /// move to a disk-backed node index here instead of this in-memory `HashMap`.
    pub fn chunk_pbf(&self, id: &str, pbf: &Path, options: ChunkOptions) -> Result<ChunkStats> {
        if options.cell_size_deg <= 0.0 || !options.cell_size_deg.is_finite() {
            return Err(GeoError::ParseError(
                "cell size must be a positive number of degrees".to_string(),
            ));
        }
        // One pass at a time: two passes over the same `<region>/cells` folder share the temporary
        // folder and leave it half written, and the cells of one filter would pile up next to the
        // other's.
        let _pass = CHUNK_LOCK.lock().unwrap_or_else(|error| error.into_inner());

        let mut ways: Vec<WayRecord> = Vec::new();
        let mut relations: Vec<RelationRecord> = Vec::new();
        let mut tagged_nodes: Vec<TaggedNode> = Vec::new();
        let mut needed: HashSet<i64> = HashSet::new();

        // Relations first: the member ways of an area relation are kept even when their own tags
        // say nothing interesting, and a `.pbf` may list a way before the relation that names it.
        let mut area_member_way_ids: HashSet<i64> = HashSet::new();
        read_elements(pbf, |element| {
            let osmpbf::Element::Relation(relation) = element else {
                return Ok(());
            };
            let tags = collect_tags(relation.tags());
            if !relation_is_interesting(&tags) {
                return Ok(());
            }
            let members: Vec<(i64, String)> = relation
                .members()
                .filter(|m| matches!(m.member_type, osmpbf::RelMemberType::Way))
                .map(|m| (m.member_id, m.role().unwrap_or_default().to_string()))
                .collect();
            if members.is_empty() {
                return Ok(());
            }
            area_member_way_ids.extend(members.iter().map(|(id, _)| *id));
            relations.push(RelationRecord {
                id: relation.id(),
                members,
                tags,
            });
            Ok(())
        })?;

        read_elements(pbf, |element| {
            match element {
                osmpbf::Element::Way(way) => {
                    let tags = collect_tags(way.tags());
                    // A way of an area relation is kept even when nothing in its own tags is
                    // interesting: the relation is what makes it a car park or a square, and the
                    // pieces of its outline are bare geometry.
                    let area_member = area_member_way_ids.contains(&way.id());
                    if !area_member && !way_is_interesting(&tags) {
                        return Ok(());
                    }
                    let refs: Vec<i64> = way.refs().collect();
                    needed.extend(refs.iter().copied());
                    ways.push(WayRecord {
                        id: way.id(),
                        refs,
                        tags,
                    });
                }
                osmpbf::Element::Node(node) => {
                    let tags = collect_tags(node.tags());
                    if node_is_interesting(&tags) {
                        tagged_nodes.push(TaggedNode {
                            id: node.id(),
                            lat: node.lat(),
                            lon: node.lon(),
                            tags,
                        });
                    }
                }
                osmpbf::Element::DenseNode(node) => {
                    let tags = collect_tags(node.tags());
                    if node_is_interesting(&tags) {
                        tagged_nodes.push(TaggedNode {
                            id: node.id(),
                            lat: node.lat(),
                            lon: node.lon(),
                            tags,
                        });
                    }
                }
                osmpbf::Element::Relation(_) => {}
            }
            Ok(())
        })?;

        let mut coords: HashMap<i64, [f64; 2]> = HashMap::with_capacity(needed.len());
        read_elements(pbf, |element| {
            let (id, lat, lon) = match element {
                osmpbf::Element::Node(node) => (node.id(), node.lat(), node.lon()),
                osmpbf::Element::DenseNode(node) => (node.id(), node.lat(), node.lon()),
                _ => return Ok(()),
            };
            if needed.contains(&id) {
                coords.insert(id, [lon, lat]);
            }
            Ok(())
        })?;
        drop(needed);

        // Register each way in every cell its box touches. Coordinates are looked up in `coords`
        // on demand instead of keeping a second copy of the whole extract in memory.
        let mut ways_per_cell: HashMap<CellId, Vec<usize>> = HashMap::new();
        let mut retained = 0_usize;
        for (index, way) in ways.iter().enumerate() {
            let Some((min_lon, min_lat, max_lon, max_lat)) = way_bounds(&way.refs, &coords) else {
                continue;
            };
            let cell_min = CellId::of_point(min_lon, min_lat, options.cell_size_deg);
            let cell_max = CellId::of_point(max_lon, max_lat, options.cell_size_deg);
            for y in cell_min.y..=cell_max.y {
                for x in cell_min.x..=cell_max.x {
                    ways_per_cell
                        .entry(CellId { x, y })
                        .or_default()
                        .push(index);
                }
            }
            retained += 1;
        }

        let mut nodes_per_cell: HashMap<CellId, Vec<usize>> = HashMap::new();
        for (idx, node) in tagged_nodes.iter().enumerate() {
            let cell = CellId::of_point(node.lon, node.lat, options.cell_size_deg);
            nodes_per_cell.entry(cell).or_default().push(idx);
        }

        // Each relation goes to every cell one of its member ways reaches, so a ring that crosses
        // a cell border is whole in the cell a query starts from.
        let mut relations_per_cell: HashMap<CellId, Vec<usize>> = HashMap::new();
        for (index, relation) in relations.iter().enumerate() {
            for (way_id, _) in &relation.members {
                let Some(way) = ways.iter().find(|w| w.id == *way_id) else {
                    continue;
                };
                let Some((min_lon, min_lat, max_lon, max_lat)) = way_bounds(&way.refs, &coords)
                else {
                    continue;
                };
                let cell_min = CellId::of_point(min_lon, min_lat, options.cell_size_deg);
                let cell_max = CellId::of_point(max_lon, max_lat, options.cell_size_deg);
                for y in cell_min.y..=cell_max.y {
                    for x in cell_min.x..=cell_max.x {
                        let list = relations_per_cell.entry(CellId { x, y }).or_default();
                        if !list.contains(&index) {
                            list.push(index);
                        }
                    }
                }
            }
        }

        let tmp = self.cells_tmp_dir(id);
        if tmp.exists() {
            fs::remove_dir_all(&tmp)?;
        }
        fs::create_dir_all(&tmp)?;

        let mut stats = ChunkStats {
            ways: retained,
            nodes: coords.len(),
            ..ChunkStats::default()
        };
        let mut cell_ids: Vec<CellId> = ways_per_cell
            .keys()
            .chain(nodes_per_cell.keys())
            .chain(relations_per_cell.keys())
            .copied()
            .collect::<HashSet<CellId>>()
            .into_iter()
            .collect();
        cell_ids.sort();

        for cell in cell_ids {
            let contents = CellContents {
                ways: ways_per_cell.remove(&cell).unwrap_or_default(),
                nodes: nodes_per_cell.remove(&cell).unwrap_or_default(),
                relations: relations_per_cell.remove(&cell).unwrap_or_default(),
            };
            let bytes = write_cell(
                &tmp,
                &cell,
                &contents,
                &ways,
                &coords,
                &tagged_nodes,
                &relations,
            )?;
            stats.bytes += bytes;
        }
        stats.cells = cell_ids_len(&tmp)?;

        let data_date = self.read_state(id).and_then(|state| state.data_date);
        let manifest = CellManifest {
            cell_size_deg: options.cell_size_deg,
            cell_count: stats.cells,
            data_date,
        };
        fs::write(
            tmp.join("manifest.json"),
            serde_json::to_vec_pretty(&manifest)?,
        )?;

        let final_dir = self.cells_dir(id);
        // The cells of the previous filter go away only once the new ones are in place: a failure
        // halfway must never leave the region without cells.
        let previous = self.cells_old_dir(id);
        if previous.exists() {
            fs::remove_dir_all(&previous)?;
        }
        if final_dir.exists() {
            fs::rename(&final_dir, &previous)?;
        }
        if let Err(error) = fs::rename(&tmp, &final_dir) {
            if previous.exists() {
                let _ = fs::rename(&previous, &final_dir);
            }
            return Err(error.into());
        }
        if previous.exists() {
            fs::remove_dir_all(&previous)?;
        }
        // The cells now exist and were built by this filter: record which one, so a later build can
        // tell this region apart from one chunked before the filter had a version.
        if let Some(mut state) = self.read_state(id) {
            state.filter_version = REGION_FILTER_VERSION;
            state.filter_signature = Some(region_filter_signature());
            self.write_state(&state)?;
        }
        Ok(stats)
    }

    /// Loads and concatenates the cells a bounding box touches, returning Overpass-shaped data.
    pub fn query_bbox(
        &self,
        id: &str,
        bbox: &BoundingBox,
        proj: &LocalProjection,
    ) -> Result<FetchOutcome<OsmData>> {
        let outcome = self.query_bbox_one(id, bbox, proj)?;
        Ok(FetchOutcome {
            data: outcome.data,
            cache_hit: true,
            source: format!("region:{id} (datos del {})", outcome.date),
            tiles: None,
        })
    }

    /// Reads several downloaded regions as one source, dropping anything shared by two of them.
    ///
    /// Ways and buildings are placed in every cell their box touches, and a way that crosses a
    /// regional frontier can be stored by both extracts. Merging by OSM id keeps each one once.
    pub fn query_bbox_many(
        &self,
        ids: &[String],
        bbox: &BoundingBox,
        proj: &LocalProjection,
    ) -> Result<FetchOutcome<OsmData>> {
        if ids.is_empty() {
            return Err(GeoError::ParseError(
                "no downloaded region covers this bounding box".to_string(),
            ));
        }
        let mut parts = Vec::with_capacity(ids.len());
        for id in ids {
            parts.push(self.query_bbox_one(id, bbox, proj)?);
        }
        let mut iter = parts.into_iter();
        let first = iter.next().expect("at least one region");
        let mut data = first.data;
        let mut dates = vec![first.date];
        for part in iter {
            merge_osm_data(&mut data, part.data);
            dates.push(part.date);
        }
        dates.sort();
        dates.dedup();
        let date = dates
            .into_iter()
            .find(|date| date != "fecha desconocida")
            .unwrap_or_else(|| "fecha desconocida".to_string());
        Ok(FetchOutcome {
            data,
            cache_hit: true,
            source: format!("region:{} (datos del {date})", ids.join("+")),
            tiles: None,
        })
    }

    fn query_bbox_one(
        &self,
        id: &str,
        bbox: &BoundingBox,
        proj: &LocalProjection,
    ) -> Result<RegionQuery> {
        let cells_dir = self.cells_dir(id);
        let manifest_raw = fs::read_to_string(cells_dir.join("manifest.json")).map_err(|e| {
            GeoError::CacheIo(std::io::Error::new(
                e.kind(),
                format!(
                    "region '{id}' has no chunked cells ({}); run the download again",
                    cells_dir.display()
                ),
            ))
        })?;
        let manifest: CellManifest = serde_json::from_str(&manifest_raw)?;

        let mut nodes: HashMap<i64, NodeElement> = HashMap::new();
        let mut ways: HashMap<i64, WayElement> = HashMap::new();
        let mut relations: HashMap<i64, RelationElement> = HashMap::new();
        for cell in CellId::for_bbox(bbox, manifest.cell_size_deg) {
            let path = cells_dir.join(cell.file_name());
            if !path.exists() {
                continue;
            }
            let payload = read_cell(&path)?;
            for element in payload.elements {
                match element {
                    CellElement::Node(node) => {
                        nodes
                            .entry(node.id)
                            .and_modify(|existing| {
                                if existing.tags.len() < node.tags.len() {
                                    existing.tags = node.tags.clone();
                                }
                            })
                            .or_insert(node);
                    }
                    CellElement::Way(way) => {
                        ways.entry(way.id).or_insert(way);
                    }
                    // A ring drawn as a relation needs its outline as a whole, so a relation that
                    // reaches into the box is kept with every member way it names, even where the
                    // piece itself only crosses the box border.
                    CellElement::Relation(relation) => {
                        relations.entry(relation.id).or_insert(relation);
                    }
                    CellElement::Other => {}
                }
            }
        }

        // En orden de id de vía, no en el del mapa de hash: el orden de las vías decide el orden
        // de las aristas del grafo y, aguas abajo, el redondeo de la rasante y las losetas, así
        // que dos tiradas iguales darían pistas distintas.
        let mut way_ids: Vec<i64> = ways.keys().copied().collect();
        way_ids.sort_unstable();
        let mut selected_ways: Vec<&WayElement> = way_ids
            .iter()
            .filter_map(|id| ways.get(id))
            .filter(|way| way_intersects_bbox(way, &nodes, bbox))
            .collect();
        let mut relation_ids: Vec<i64> = relations.keys().copied().collect();
        relation_ids.sort_unstable();
        let selected_relations: Vec<&RelationElement> = relation_ids
            .iter()
            .filter_map(|id| relations.get(id))
            .filter(|relation| {
                relation.members.iter().any(|member| {
                    ways.get(&member.reference).is_some_and(|way| {
                        way_intersects_bbox(way, &nodes, bbox)
                    })
                })
            })
            .collect();
        // The pieces of a kept outline are part of the answer even when their own box misses the
        // query: without them the reader cannot close the ring.
        let mut selected_ids: HashSet<i64> = selected_ways.iter().map(|way| way.id).collect();
        for relation in &selected_relations {
            for member in &relation.members {
                if selected_ids.insert(member.reference) {
                    if let Some(way) = ways.get(&member.reference) {
                        selected_ways.push(way);
                    }
                }
            }
        }
        let mut needed_nodes: HashSet<i64> = HashSet::new();
        for way in &selected_ways {
            needed_nodes.extend(way.nodes.iter().copied());
        }
        for node in nodes.values() {
            if !node.tags.is_empty() && bbox_contains(bbox, node.lon, node.lat) {
                needed_nodes.insert(node.id);
            }
        }

        let mut json = String::with_capacity(needed_nodes.len() * 48 + selected_ways.len() * 64);
        json.push_str("{\"elements\":[");
        let mut first = true;
        let mut node_ids: Vec<i64> = needed_nodes.into_iter().collect();
        node_ids.sort_unstable();
        for node_id in node_ids {
            let Some(node) = nodes.get(&node_id) else {
                continue;
            };
            if !first {
                json.push(',');
            }
            first = false;
            write_node_json(&mut json, node);
        }
        for way in &selected_ways {
            if !first {
                json.push(',');
            }
            first = false;
            write_way_json(&mut json, way);
        }
        for relation in &selected_relations {
            if !first {
                json.push(',');
            }
            first = false;
            write_relation_json(&mut json, relation);
        }
        json.push_str("]}");

        let data = parse_overpass_json(&json, proj)?;
        let state = self.read_state(id);
        let date = state
            .as_ref()
            .and_then(|state| state.data_date.clone())
            .or(manifest.data_date)
            .unwrap_or_else(|| "fecha desconocida".to_string());
        Ok(RegionQuery { data, date })
    }

    /// Tagged `place` nodes of the installed regions that cover `bbox`, projected with `proj`.
    ///
    /// Only the nodes are read: the ways of the cells are skipped, so asking around the two ends
    /// of a route stays cheap. Used to name the villages at the ends of the suggested track, which
    /// are usually outside the narrow corridor the route itself is snapped on.
    pub fn place_nodes(&self, bbox: &BoundingBox, proj: &LocalProjection) -> Vec<OsmNode> {
        let mut nodes: HashMap<i64, OsmNode> = HashMap::new();
        for (meta, _state) in self.regions_covering(bbox) {
            let cells_dir = self.cells_dir(&meta.id);
            let Ok(manifest_raw) = fs::read_to_string(cells_dir.join("manifest.json")) else {
                continue;
            };
            let Ok(manifest) = serde_json::from_str::<CellManifest>(&manifest_raw) else {
                continue;
            };
            for cell in CellId::for_bbox(bbox, manifest.cell_size_deg) {
                let path = cells_dir.join(cell.file_name());
                if !path.exists() {
                    continue;
                }
                let Ok(payload) = read_cell(&path) else {
                    continue;
                };
                for element in payload.elements {
                    let CellElement::Node(node) = element else {
                        continue;
                    };
                    if !node.tags.contains_key("place")
                        || !bbox_contains(bbox, node.lon, node.lat)
                    {
                        continue;
                    }
                    let [x, z] = proj.project(node.lat, node.lon);
                    nodes.entry(node.id).or_insert(OsmNode {
                        id: node.id,
                        lat: node.lat,
                        lon: node.lon,
                        x,
                        z,
                        tags: node.tags,
                    });
                }
            }
        }
        let mut out: Vec<OsmNode> = nodes.into_values().collect();
        out.sort_by_key(|node| node.id);
        out
    }

    /// Settlement areas (`place=city|town|village|hamlet|municipality` on a closed way) of the
    /// installed regions that cover `bbox`, labelled with the centroid of the outline the cell
    /// carries and projected with `proj`.
    ///
    /// The chunk filter keeps those ways and not the relations: a settlement relation is a
    /// municipality boundary the size of a district, and keeping every one of them would weigh
    /// more than the rest of the extract. The online query reads those with `out center`, which
    /// brings the label point the map itself puts on them.
    pub fn place_areas(&self, bbox: &BoundingBox, proj: &LocalProjection) -> Vec<PlaceArea> {
        let mut areas: HashMap<i64, PlaceArea> = HashMap::new();
        for (meta, _state) in self.regions_covering(bbox) {
            let cells_dir = self.cells_dir(&meta.id);
            let Ok(manifest_raw) = fs::read_to_string(cells_dir.join("manifest.json")) else {
                continue;
            };
            let Ok(manifest) = serde_json::from_str::<CellManifest>(&manifest_raw) else {
                continue;
            };
            for cell in CellId::for_bbox(bbox, manifest.cell_size_deg) {
                let path = cells_dir.join(cell.file_name());
                if !path.exists() {
                    continue;
                }
                let Ok(payload) = read_cell(&path) else {
                    continue;
                };
                let coords: HashMap<i64, (f64, f64)> = payload
                    .elements
                    .iter()
                    .filter_map(|element| match element {
                        CellElement::Node(node) => Some((node.id, (node.lon, node.lat))),
                        _ => None,
                    })
                    .collect();
                for element in &payload.elements {
                    let CellElement::Way(way) = element else {
                        continue;
                    };
                    if areas.contains_key(&way.id) {
                        continue;
                    }
                    let Some((kind, name)) = settlement_area_tags(&way.tags) else {
                        continue;
                    };
                    let points: Vec<[f64; 2]> = way
                        .nodes
                        .iter()
                        .filter_map(|node_id| coords.get(node_id).map(|&(lon, lat)| [lon, lat]))
                        .collect();
                    let Some([lon, lat]) = outline_centroid(&points) else {
                        continue;
                    };
                    if !bbox_contains(bbox, lon, lat) {
                        continue;
                    }
                    let [x, z] = proj.project(lat, lon);
                    areas.insert(
                        way.id,
                        PlaceArea {
                            id: way.id,
                            kind,
                            name,
                            x,
                            z,
                        },
                    );
                }
            }
        }
        let mut out: Vec<PlaceArea> = areas.into_values().collect();
        out.sort_by_key(|area| area.id);
        out
    }

    /// Deletes the region folder (extract, cells and state). Returns the bytes freed, or 0 when
    /// the region was not installed.
    pub fn remove(&self, id: &str) -> Result<u64> {
        let dir = self.region_dir(id);
        if !dir.is_dir() {
            return Ok(0);
        }
        let bytes = directory_size(&dir);
        fs::remove_dir_all(&dir)?;
        Ok(bytes)
    }

    /// Cell count and total size of the chunked cells of a region.
    pub fn cells_usage(&self, id: &str) -> (usize, u64) {
        let dir = self.cells_dir(id);
        let Ok(entries) = fs::read_dir(&dir) else {
            return (0, 0);
        };
        let mut count = 0;
        let mut bytes = 0;
        for entry in entries.flatten() {
            let name = entry.file_name();
            if name == "manifest.json" {
                continue;
            }
            if let Ok(meta) = entry.metadata() {
                count += 1;
                bytes += meta.len();
            }
        }
        (count, bytes)
    }
}

struct WayRecord {
    id: i64,
    refs: Vec<i64>,
    tags: HashMap<String, String>,
}

/// An area relation kept in a cell: its member ways with their roles, and its own tags.
struct RelationRecord {
    id: i64,
    members: Vec<(i64, String)>,
    tags: HashMap<String, String>,
}

/// What one cell holds, as indexes into the extract-wide tables: its ways, its tagged nodes and
/// the relations whose outline it carries.
struct CellContents {
    ways: Vec<usize>,
    nodes: Vec<usize>,
    relations: Vec<usize>,
}

struct RegionQuery {
    data: OsmData,
    date: String,
}

struct TaggedNode {
    id: i64,
    lat: f64,
    lon: f64,
    tags: HashMap<String, String>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
struct NodeElement {
    id: i64,
    lat: f64,
    lon: f64,
    #[serde(default)]
    tags: HashMap<String, String>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
struct WayElement {
    id: i64,
    #[serde(default)]
    nodes: Vec<i64>,
    #[serde(default)]
    tags: HashMap<String, String>,
}

/// One member of a relation read back from a cell.
#[derive(Debug, Clone, Serialize, Deserialize)]
struct RelationMemberElement {
    #[serde(rename = "type", default)]
    kind: String,
    #[serde(rename = "ref", default)]
    reference: i64,
    #[serde(default)]
    role: String,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
struct RelationElement {
    id: i64,
    #[serde(default)]
    members: Vec<RelationMemberElement>,
    #[serde(default)]
    tags: HashMap<String, String>,
}

#[derive(Debug, Deserialize)]
struct CellPayload {
    #[serde(default)]
    elements: Vec<CellElement>,
}

#[derive(Debug, Deserialize)]
#[serde(tag = "type", rename_all = "lowercase")]
enum CellElement {
    Node(NodeElement),
    Way(WayElement),
    Relation(RelationElement),
    #[serde(other)]
    Other,
}

fn collect_tags<'a>(tags: impl Iterator<Item = (&'a str, &'a str)>) -> HashMap<String, String> {
    tags.map(|(key, value)| (key.to_string(), value.to_string()))
        .collect()
}

/// Same way filter as `OverpassClient::build_query`.
pub fn way_is_interesting(tags: &HashMap<String, String>) -> bool {
    tags.contains_key("highway")
        || tags.contains_key("building")
        || tags.contains_key("historic")
        || tags.contains_key("waterway")
        || tags.contains_key("landuse")
        || tags.contains_key("natural")
        || tags
            .get("barrier")
            .is_some_and(|v| matches!(v.as_str(), "wall" | "city_wall"))
        || tags.get("man_made").map(String::as_str) == Some("tower")
        || tags.get("leisure").map(String::as_str) == Some("park")
        || tags.get("amenity").map(String::as_str) == Some("parking")
        || tags.get("place").map(String::as_str) == Some("square")
        // A settlement drawn as a closed outline: the card's city and the suggested name read its
        // centroid where OSM gave the place no node. The relation spelling of the same thing is a
        // municipality the size of a district and is left to the online query.
        || settlement_area_tags(tags).is_some()
        || tags.get("area:highway").is_some()
        // Same rule as the Overpass query: a footway drawn as an outline of a plaza, and the
        // `area=yes` form of a pedestrian area.
        || (tags.get("highway").map(String::as_str) == Some("pedestrian")
            && tags.get("area").is_some())
}

/// Relations whose members the pipeline stitches into an area: a car park, a square or a paved
/// outline drawn as a multipolygon. Their member ways are kept by the chunker even when their own
/// tags are bare geometry.
pub fn relation_is_interesting(tags: &HashMap<String, String>) -> bool {
    tags.get("amenity")
        .is_some_and(|v| v.trim().eq_ignore_ascii_case("parking"))
        || tags
            .get("place")
            .is_some_and(|v| v.trim().eq_ignore_ascii_case("square"))
        || tags.get("area:highway").is_some()
        || (tags.get("highway").map(String::as_str) == Some("pedestrian")
            && tags.get("area").is_some())
}

/// Tagged nodes the pipeline uses (lamps, traffic lights, signs, crossings, give-way,
/// single trees, and the `place` nodes that name the card's city and the suggested name).
pub fn node_is_interesting(tags: &HashMap<String, String>) -> bool {
    tags.contains_key("traffic_sign")
        || tags.contains_key("place")
        || tags
            .get("highway")
            .map(String::as_str)
            .is_some_and(|value| INTERESTING_NODE_HIGHWAYS.contains(&value))
        || tags
            .get("natural")
            .is_some_and(|value| value.trim().eq_ignore_ascii_case("tree"))
}

fn merge_osm_data(target: &mut OsmData, source: OsmData) {
    let OsmData {
        nodes,
        ways,
        buildings,
        land_cover,
        street_lights,
        traffic_signs,
        parking_lots,
        paved_outlines,
        squares,
        waterways,
        forest_zones,
        trees,
        tree_rows,
        walls,
        castle_walls,
        ..
    } = source;
    for (id, node) in nodes {
        target
            .nodes
            .entry(id)
            .and_modify(|existing| {
                if existing.tags.len() < node.tags.len() {
                    existing.tags = node.tags.clone();
                }
            })
            .or_insert(node);
    }
    merge_by_id(&mut target.ways, ways, |way| way.id);
    merge_by_id(&mut target.buildings, buildings, |building| building.id);
    merge_by_id(&mut target.land_cover, land_cover, |zone| zone.id);
    merge_by_id(&mut target.street_lights, street_lights, |light| light.id);
    merge_by_id(&mut target.traffic_signs, traffic_signs, |sign| sign.id);
    merge_by_id(&mut target.parking_lots, parking_lots, |lot| lot.id);
    merge_by_id(&mut target.paved_outlines, paved_outlines, |outline| {
        outline.id
    });
    merge_by_id(&mut target.squares, squares, |square| square.id);
    merge_by_id(&mut target.waterways, waterways, |waterway| waterway.id);
    merge_by_id(&mut target.trees, trees, |tree| tree.id);
    merge_by_id(&mut target.tree_rows, tree_rows, |row| row.id);
    merge_by_id(&mut target.walls, walls, |wall| wall.id);
    merge_by_id(&mut target.castle_walls, castle_walls, |wall| wall.id);
    for zone in forest_zones {
        if !target.forest_zones.contains(&zone) {
            target.forest_zones.push(zone);
        }
    }
}

fn merge_by_id<T>(target: &mut Vec<T>, source: Vec<T>, id: fn(&T) -> i64) {
    let mut seen: HashSet<i64> = target.iter().map(id).collect();
    for item in source {
        if seen.insert(id(&item)) {
            target.push(item);
        }
    }
}

fn read_elements(
    pbf: &Path,
    mut visit: impl FnMut(osmpbf::Element<'_>) -> Result<()>,
) -> Result<()> {
    let reader = osmpbf::ElementReader::from_path(pbf)
        .map_err(|e| GeoError::ParseError(format!("cannot open {}: {e}", pbf.display())))?;
    let mut failure: Option<GeoError> = None;
    reader
        .for_each(|element| {
            if failure.is_some() {
                return;
            }
            if let Err(e) = visit(element) {
                failure = Some(e);
            }
        })
        .map_err(|e| GeoError::ParseError(format!("cannot read {}: {e}", pbf.display())))?;
    match failure {
        Some(e) => Err(e),
        None => Ok(()),
    }
}

/// Bounding box of a way's known nodes, or `None` when fewer than two are present.
fn way_bounds(
    refs: &[i64],
    coords: &HashMap<i64, [f64; 2]>,
) -> Option<(f64, f64, f64, f64)> {
    let mut min_lon = f64::INFINITY;
    let mut min_lat = f64::INFINITY;
    let mut max_lon = f64::NEG_INFINITY;
    let mut max_lat = f64::NEG_INFINITY;
    let mut found = 0;
    for node_id in refs {
        let Some(point) = coords.get(node_id) else {
            continue;
        };
        found += 1;
        min_lon = min_lon.min(point[0]);
        min_lat = min_lat.min(point[1]);
        max_lon = max_lon.max(point[0]);
        max_lat = max_lat.max(point[1]);
    }
    (found >= 2).then_some((min_lon, min_lat, max_lon, max_lat))
}

fn directory_size(dir: &Path) -> u64 {
    let Ok(entries) = fs::read_dir(dir) else {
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

fn cell_ids_len(dir: &Path) -> Result<usize> {
    let entries = fs::read_dir(dir)?;
    Ok(entries
        .flatten()
        .filter(|entry| entry.file_name() != "manifest.json")
        .count())
}

fn write_cell(
    dir: &Path,
    cell: &CellId,
    contents: &CellContents,
    ways: &[WayRecord],
    coords: &HashMap<i64, [f64; 2]>,
    tagged_nodes: &[TaggedNode],
    relations: &[RelationRecord],
) -> Result<u64> {
    let way_indices = contents.ways.as_slice();
    let node_indices = contents.nodes.as_slice();
    let relation_indices = contents.relations.as_slice();
    // Ways stored in this cell bring their full geometry, so the cell is self-contained.
    let mut nodes: HashMap<i64, NodeElement> = HashMap::new();
    for &index in way_indices {
        for node_id in &ways[index].refs {
            if let Some(point) = coords.get(node_id) {
                nodes.entry(*node_id).or_insert(NodeElement {
                    id: *node_id,
                    lat: point[1],
                    lon: point[0],
                    tags: HashMap::new(),
                });
            }
        }
    }
    for &index in node_indices {
        let node = &tagged_nodes[index];
        nodes.insert(
            node.id,
            NodeElement {
                id: node.id,
                lat: node.lat,
                lon: node.lon,
                tags: node.tags.clone(),
            },
        );
    }

    let mut json = String::with_capacity(nodes.len() * 64 + way_indices.len() * 128);
    json.push_str("{\"elements\":[");
    let mut node_ids: Vec<&i64> = nodes.keys().collect();
    node_ids.sort_unstable();
    let mut first = true;
    for node_id in node_ids {
        let node = &nodes[node_id];
        if !first {
            json.push(',');
        }
        first = false;
        write_node_json(&mut json, node);
    }
    for &index in way_indices {
        if !first {
            json.push(',');
        }
        first = false;
        let way = &ways[index];
        json.push_str("{\"type\":\"way\",\"id\":");
        json.push_str(&way.id.to_string());
        json.push_str(",\"nodes\":[");
        let mut first_node = true;
        for node_id in &way.refs {
            if !coords.contains_key(node_id) {
                continue;
            }
            if !first_node {
                json.push(',');
            }
            first_node = false;
            json.push_str(&node_id.to_string());
        }
        json.push_str("],\"tags\":");
        write_tags_json(&mut json, &way.tags);
        json.push('}');
    }
    // The relations of this cell, with every member way present in the same cell: the reader
    // stitches their outlines into a ring, and a piece it cannot see is a park with a gap.
    for &index in relation_indices {
        let relation = &relations[index];
        if !first {
            json.push(',');
        }
        first = false;
        json.push_str("{\"type\":\"relation\",\"id\":");
        json.push_str(&relation.id.to_string());
        json.push_str(",\"members\":[");
        let mut first_member = true;
        for (way_id, role) in &relation.members {
            if !way_indices.iter().any(|&w| ways[w].id == *way_id) {
                continue;
            }
            if !first_member {
                json.push(',');
            }
            first_member = false;
            json.push_str("{\"type\":\"way\",\"ref\":");
            json.push_str(&way_id.to_string());
            json.push_str(",\"role\":");
            json.push_str(&serde_json::to_string(role).unwrap_or_else(|_| "\"\"".to_string()));
            json.push('}');
        }
        json.push_str("],\"tags\":");
        write_tags_json(&mut json, &relation.tags);
        json.push('}');
    }
    json.push_str("]}");

    let mut encoder = GzEncoder::new(Vec::new(), Compression::default());
    encoder.write_all(json.as_bytes())?;
    let compressed = encoder.finish()?;
    let path = dir.join(cell.file_name());
    fs::write(&path, &compressed)?;
    Ok(compressed.len() as u64)
}

fn write_node_json(out: &mut String, node: &NodeElement) {
    out.push_str("{\"type\":\"node\",\"id\":");
    out.push_str(&node.id.to_string());
    out.push_str(",\"lat\":");
    out.push_str(&format!("{:.7}", node.lat));
    out.push_str(",\"lon\":");
    out.push_str(&format!("{:.7}", node.lon));
    out.push_str(",\"tags\":");
    write_tags_json(out, &node.tags);
    out.push('}');
}

fn write_way_json(out: &mut String, way: &WayElement) {
    out.push_str("{\"type\":\"way\",\"id\":");
    out.push_str(&way.id.to_string());
    out.push_str(",\"nodes\":[");
    let mut first = true;
    for node_id in &way.nodes {
        if !first {
            out.push(',');
        }
        first = false;
        out.push_str(&node_id.to_string());
    }
    out.push_str("],\"tags\":");
    write_tags_json(out, &way.tags);
    out.push('}');
}

fn write_relation_json(out: &mut String, relation: &RelationElement) {
    out.push_str("{\"type\":\"relation\",\"id\":");
    out.push_str(&relation.id.to_string());
    out.push_str(",\"members\":[");
    let mut first = true;
    for member in &relation.members {
        if !first {
            out.push(',');
        }
        first = false;
        out.push_str("{\"type\":");
        out.push_str(&serde_json::to_string(&member.kind).unwrap_or_else(|_| "\"way\"".to_string()));
        out.push_str(",\"ref\":");
        out.push_str(&member.reference.to_string());
        out.push_str(",\"role\":");
        out.push_str(&serde_json::to_string(&member.role).unwrap_or_else(|_| "\"\"".to_string()));
        out.push('}');
    }
    out.push_str("],\"tags\":");
    write_tags_json(out, &relation.tags);
    out.push('}');
}

fn write_tags_json(out: &mut String, tags: &HashMap<String, String>) {
    out.push('{');
    let mut keys: Vec<&String> = tags.keys().collect();
    keys.sort();
    let mut first = true;
    for key in keys {
        if !first {
            out.push(',');
        }
        first = false;
        // serde_json escapes quotes and control characters for us.
        out.push_str(&serde_json::to_string(key).unwrap_or_else(|_| "\"\"".to_string()));
        out.push(':');
        out.push_str(
            &serde_json::to_string(&tags[key]).unwrap_or_else(|_| "\"\"".to_string()),
        );
    }
    out.push('}');
}

fn read_cell(path: &Path) -> Result<CellPayload> {
    let bytes = fs::read(path)?;
    let mut decoder = GzDecoder::new(&bytes[..]);
    let mut json = String::new();
    decoder.read_to_string(&mut json)?;
    Ok(serde_json::from_str(&json)?)
}

fn bbox_contains(bbox: &BoundingBox, lon: f64, lat: f64) -> bool {
    lon >= bbox.min_lon && lon <= bbox.max_lon && lat >= bbox.min_lat && lat <= bbox.max_lat
}

fn way_intersects_bbox(
    way: &WayElement,
    nodes: &HashMap<i64, NodeElement>,
    bbox: &BoundingBox,
) -> bool {
    let mut min_lon = f64::INFINITY;
    let mut min_lat = f64::INFINITY;
    let mut max_lon = f64::NEG_INFINITY;
    let mut max_lat = f64::NEG_INFINITY;
    let mut found = false;
    for node_id in &way.nodes {
        let Some(node) = nodes.get(node_id) else {
            continue;
        };
        found = true;
        min_lon = min_lon.min(node.lon);
        min_lat = min_lat.min(node.lat);
        max_lon = max_lon.max(node.lon);
        max_lat = max_lat.max(node.lat);
    }
    found
        && min_lon <= bbox.max_lon
        && max_lon >= bbox.min_lon
        && min_lat <= bbox.max_lat
        && max_lat >= bbox.min_lat
}

/// Windows- and Unix-safe atomic file write (write temp file, then replace destination).
fn write_atomic(dir: &Path, target: &Path, bytes: &[u8]) -> Result<()> {
    fs::create_dir_all(dir)?;
    let tmp = dir.join(format!(
        "{}.tmp",
        target
            .file_name()
            .and_then(|name| name.to_str())
            .unwrap_or("region")
    ));
    fs::write(&tmp, bytes)?;
    if target.exists() {
        let _ = fs::remove_file(target);
    }
    fs::rename(&tmp, target)?;
    Ok(())
}

/// Renders a Unix timestamp as a `YYYY-MM-DD` UTC date.
pub fn format_unix_date(unix: u64) -> String {
    let days = (unix / 86_400) as i64;
    let z = days + 719_468;
    let era = if z >= 0 { z } else { z - 146_096 } / 146_097;
    let doe = z - era * 146_097;
    let yoe = (doe - doe / 1460 + doe / 36_524 - doe / 146_096) / 365;
    let y = yoe + era * 400;
    let doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    let mp = (5 * doy + 2) / 153;
    let d = doy - (153 * mp + 2) / 5 + 1;
    let m = if mp < 10 { mp + 3 } else { mp - 9 };
    let year = if m <= 2 { y + 1 } else { y };
    format!("{year:04}-{m:02}-{d:02}")
}

/// Current Unix timestamp in seconds.
pub fn unix_now() -> u64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map(|elapsed| elapsed.as_secs())
        .unwrap_or(0)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A closed car park drawn as two open pieces, the way a big lot is mapped.
    fn multiplygon_pieces() -> (Vec<WayRecord>, Vec<RelationRecord>) {
        let ways = vec![
            WayRecord {
                id: 501,
                refs: vec![1, 2, 3],
                tags: HashMap::new(),
            },
            WayRecord {
                id: 502,
                refs: vec![3, 4, 1],
                tags: HashMap::new(),
            },
        ];
        let relations = vec![RelationRecord {
            id: 900,
            members: vec![(501, "outer".to_string()), (502, "outer".to_string())],
            tags: HashMap::from([
                ("type".to_string(), "multipolygon".to_string()),
                ("amenity".to_string(), "parking".to_string()),
            ]),
        }];
        (ways, relations)
    }

    #[test]
    fn a_cell_writes_its_relation_with_the_member_ways_it_needs() {
        let dir = std::env::temp_dir().join(format!("tc-cell-{}", unix_now()));
        fs::create_dir_all(&dir).unwrap();
        let (ways, relations) = multiplygon_pieces();
        let mut coords: HashMap<i64, [f64; 2]> = HashMap::new();
        for (i, id) in [1_i64, 2, 3, 4].iter().enumerate() {
            coords.insert(*id, [-1.0 + 0.001 * i as f64, 40.0]);
        }
        let contents = CellContents {
            ways: vec![0, 1],
            nodes: Vec::new(),
            relations: vec![0],
        };
        let cell = CellId { x: 0, y: 0 };
        write_cell(&dir, &cell, &contents, &ways, &coords, &[], &relations).unwrap();

        let payload = read_cell(&dir.join(cell.file_name())).unwrap();
        let relation = payload
            .elements
            .iter()
            .find_map(|e| match e {
                CellElement::Relation(relation) => Some(relation),
                _ => None,
            })
            .expect("the cell must keep the relation");
        assert_eq!(relation.id, 900);
        assert_eq!(relation.members.len(), 2, "both outline pieces survive");
        assert_eq!(relation.tags.get("amenity").map(String::as_str), Some("parking"));
        fs::remove_dir_all(&dir).ok();
    }

    #[test]
    fn a_member_way_with_bare_tags_is_kept_so_the_outline_closes() {
        // The pieces of a multipolygon are bare geometry: no tag of their own is interesting, so
        // the way filter alone would throw them away and leave the ring open.
        assert!(
            !way_is_interesting(&HashMap::new()),
            "sanity: bare geometry is not interesting on its own"
        );
        let rel_tags = HashMap::from([
            ("type".to_string(), "multipolygon".to_string()),
            ("amenity".to_string(), "parking".to_string()),
        ]);
        assert!(
            relation_is_interesting(&rel_tags),
            "but the relation that names it is, and that is what keeps its ways"
        );
    }

    #[test]
    fn an_area_outline_and_a_plaza_are_kept_by_the_filter() {
        for (key, value) in [("area:highway", "service"), ("area:highway", "residential")] {
            let tags = HashMap::from([(key.to_string(), value.to_string())]);
            assert!(
                way_is_interesting(&tags),
                "`{key}={value}` is a paved outline the pipeline uses"
            );
        }
        let pedestrian_area = HashMap::from([
            ("highway".to_string(), "pedestrian".to_string()),
            ("area".to_string(), "yes".to_string()),
        ]);
        assert!(
            way_is_interesting(&pedestrian_area),
            "a pedestrian area is a plaza to pave"
        );
    }
}
