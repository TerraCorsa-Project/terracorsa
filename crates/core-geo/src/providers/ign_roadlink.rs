// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 TerraCorsa Contributors

//! Official road network from Spain's IGN (`IGR Redes de Transporte`, INSPIRE Transport Networks).
//!
//! The service is a WFS 2.0.0 at [`IGN_ROADLINK_WFS_URL`] whose `tn-ro:RoadLink` layer carries the
//! geometry only: lanes, surface, form of way, functional class, width and speed limit are optional
//! properties that a national network may publish as free-standing objects referencing the link
//! (`tn-ro:NumberOfLanes`, `tn-ro:RoadSurfaceCategory`…) or inline in the link itself. Both are read
//! here, and every field is optional because the service populates them where it wants.
//!
//! Parsing is pure: no request is made in this module's tests, and a response with no attributes
//! parses into links with every field `None`.
//!
//! [`IgnRoadLinkClient`] is also a [`VectorProvider`] of road links for a registry to hold, while
//! the build calls [`IgnRoadLinkClient::fetch_bbox`] directly: the journal needs the request and
//! cache tallies and the offline mode, which a plain feature list does not carry.

use std::collections::{HashMap, HashSet};
use std::fs;
use std::path::{Path, PathBuf};
use std::sync::{Arc, OnceLock};
use std::time::{Duration, Instant};

use roxmltree::{Document, Node};

use crate::error::{GeoError, Result};
use crate::square::Squared;
use crate::proj::LocalProjection;
use crate::providers::cache::write_file_atomic;
use crate::providers::http::{
    CurlHttpTransport, HttpMethod, HttpTransport,
};
use crate::providers::manifest::{load_builtin_manifests, CoverageSpec};
use crate::providers::ortho_grid::{ortho_grid_tiles_covering, OrthoGridTile};
use crate::providers::osm::{Sleeper, ThreadSleeper};
use crate::providers::registry::VectorProvider;
use crate::types::{BoundingBox, HighwayKind, OfficialRoadWayInfo, OsmData, SurfaceType};

pub use crate::types::OfficialRoadField;

/// INSPIRE Transport Networks WFS 2.0.0 endpoint (https only, no `MAXSIZE` advertised).
pub const IGN_ROADLINK_WFS_URL: &str = "https://servicios.idee.es/wfs-inspire/transportes";

/// Name shown in the run journal for this source.
pub const IGN_ROADLINK_PROVIDER_NAME: &str = "IGN España · IGR Redes de Transporte (INSPIRE)";

/// Identifier kept next to each road so the journal can say where a field came from.
pub const IGN_ROADLINK_PROVIDER_ID: &str = "ign_roadlink";

/// Licence of the source: reuse allowed with attribution.
pub const IGN_ROADLINK_LICENSE: &str = "CC BY 4.0 scne.es";

const CRS84_HINT: &str = "CRS84";

/// Whether an official network says the carriageway is sealed.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum OfficialSurface {
    Paved,
    Unpaved,
}

/// `tn-ro:FormOfWayValue`: the shape of the carriageway, not its hierarchy.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum OfficialFormOfWay {
    Motorway,
    SingleCarriageway,
    DualCarriageway,
    Roundabout,
    SlipRoad,
    TractorRoad,
    Other,
}

impl OfficialFormOfWay {
    /// Reads the code list value of a `FormOfWay` reference.
    pub fn from_code_list(value: &str) -> Option<Self> {
        match value {
            "motorway" => Some(Self::Motorway),
            "singleCarriageway" => Some(Self::SingleCarriageway),
            "dualCarriageway" => Some(Self::DualCarriageway),
            "roundabout" => Some(Self::Roundabout),
            "slipRoad" => Some(Self::SlipRoad),
            "tractorRoad" => Some(Self::TractorRoad),
            "enclosedTrafficArea" | "walkingStreet" | "pedestrianZone" | "serviceRoad" | "other" => {
                Some(Self::Other)
            }
            _ => None,
        }
    }

    /// Whether a link of this shape may be driven in a loop and needs no centre line.
    pub fn is_roundabout(self) -> bool {
        matches!(self, Self::Roundabout)
    }
}

/// `tn-ro:FunctionalRoadClassValue`: the road's place in the network hierarchy, main road first.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub enum OfficialRoadClass {
    MainRoad,
    FirstClass,
    SecondClass,
    ThirdClass,
    FourthClass,
    FifthClass,
    SixthClass,
    SeventhClass,
    EighthClass,
    NinthClass,
}

impl OfficialRoadClass {
    /// Reads the code list value of a `FunctionalRoadClass` reference.
    pub fn from_code_list(value: &str) -> Option<Self> {
        match value {
            "mainRoad" => Some(Self::MainRoad),
            "firstClass" => Some(Self::FirstClass),
            "secondClass" => Some(Self::SecondClass),
            "thirdClass" => Some(Self::ThirdClass),
            "fourthClass" => Some(Self::FourthClass),
            "fifthClass" => Some(Self::FifthClass),
            "sixthClass" => Some(Self::SixthClass),
            "seventhClass" => Some(Self::SeventhClass),
            "eighthClass" => Some(Self::EighthClass),
            "ninthClass" => Some(Self::NinthClass),
            _ => None,
        }
    }

    /// Position in the hierarchy, `1` for a motorway-class main road.
    pub fn rank(self) -> u8 {
        match self {
            Self::MainRoad => 1,
            Self::FirstClass => 2,
            Self::SecondClass => 3,
            Self::ThirdClass => 4,
            Self::FourthClass => 5,
            Self::FifthClass => 6,
            Self::SixthClass => 7,
            Self::SeventhClass => 8,
            Self::EighthClass => 9,
            Self::NinthClass => 10,
        }
    }
}

/// One official road link: a stretch of carriageway between two network nodes.
#[derive(Debug, Clone, PartialEq)]
pub struct OfficialRoadLink {
    /// GML identifier of the link, which is what the free-standing property objects reference.
    pub id: String,
    /// Centre line as `[lat, lon]` pairs in the order the service declares.
    pub geometry: Vec<[f64; 2]>,
    pub lanes: Option<u8>,
    pub width_m: Option<f32>,
    pub surface: Option<OfficialSurface>,
    pub speed_limit_kmh: Option<u16>,
    pub form_of_way: Option<OfficialFormOfWay>,
    pub class: Option<OfficialRoadClass>,
    pub name: Option<String>,
}

impl OfficialRoadLink {
    /// Whether the link carries anything worth matching a road against.
    pub fn has_attributes(&self) -> bool {
        self.lanes.is_some()
            || self.width_m.is_some()
            || self.surface.is_some()
            || self.speed_limit_kmh.is_some()
            || self.form_of_way.is_some()
            || self.class.is_some()
            || self.name.is_some()
    }

    /// Trailing digit block of the identifier, shared by the link and the objects that describe it.
    pub fn number(&self) -> Option<&str> {
        link_number(&self.id)
    }
}

/// A free-standing property object, tied to the link it describes.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct OfficialLinkProperty<T> {
    /// GML identifier of the referenced `tn-ro:RoadLink`.
    pub link_id: String,
    pub value: T,
}

/// Reads every `tn-ro:RoadLink` of a `wfs:FeatureCollection`, including inline optional properties.
pub fn parse_roadlink_gml(xml: &str) -> Result<Vec<OfficialRoadLink>> {
    let doc = parse_document(xml)?;
    let mut links = Vec::new();
    for node in doc
        .descendants()
        .filter(|n| LocalTag::ROAD_LINK.matches(n))
    {
        let Some(id) = node.attribute(("http://www.opengis.net/gml/3.2", "id")) else {
            continue;
        };
        let geometry = parse_centreline(node);
        if geometry.len() < 2 {
            continue;
        }
        links.push(OfficialRoadLink {
            id: id.to_string(),
            geometry,
            lanes: inline_text(node, "numberOfLanes").and_then(|raw| raw.parse().ok()),
            width_m: inline_text(node, "width").and_then(|raw| parse_decimal(&raw)),
            surface: inline_href(node, "surfaceCategory").and_then(|value| match value.as_str() {
                "paved" => Some(OfficialSurface::Paved),
                "unpaved" => Some(OfficialSurface::Unpaved),
                _ => None,
            }),
            speed_limit_kmh: inline_text(node, "speedLimitValue")
                .or_else(|| inline_text(node, "speedLimit"))
                .and_then(|raw| parse_speed(&raw)),
            form_of_way: inline_href(node, "formOfWay")
                .and_then(|value| OfficialFormOfWay::from_code_list(&value)),
            class: inline_href(node, "functionalRoadClass")
                .and_then(|value| OfficialRoadClass::from_code_list(&value)),
            name: inline_text(node, "roadName")
                .or_else(|| inline_text(node, "name"))
                .map(|name| name.trim().to_string())
                .filter(|name| !name.is_empty()),
        });
    }
    Ok(links)
}

/// Reads a `tn-ro:NumberOfLanes` collection, one entry per link.
///
/// Two objects in the same direction are two objects for the same carriageway, and an object that
/// applies to both directions already counts the whole road: both cases end up as the total lanes.
pub fn parse_number_of_lanes_gml(xml: &str) -> Result<Vec<OfficialLinkProperty<u8>>> {
    let doc = parse_document(xml)?;
    let mut order: Vec<String> = Vec::new();
    let mut totals: HashMap<String, (Option<u8>, u8)> = HashMap::new();
    for node in doc
        .descendants()
        .filter(|n| LocalTag::NUMBER_OF_LANES.matches(n))
    {
        let Some(link_id) = referenced_link(node) else {
            continue;
        };
        let Some(lanes) = inline_text(node, "numberOfLanes").and_then(|raw| raw.trim().parse::<u8>().ok())
        else {
            continue;
        };
        let both = inline_href(node, "applicableDirection")
            .or_else(|| inline_href(node, "direction"))
            .is_none_or(|direction| direction == "bothDirections");
        let entry = totals.entry(link_id.clone()).or_insert_with(|| {
            order.push(link_id);
            (None, 0)
        });
        if both {
            entry.0 = Some(entry.0.map_or(lanes, |current| current.max(lanes)));
        } else {
            entry.1 = entry.1.saturating_add(lanes);
        }
    }
    Ok(order
        .into_iter()
        .filter_map(|link_id| {
            let (both, one_way) = totals.get(&link_id).copied()?;
            let value = both.unwrap_or(one_way);
            (value > 0).then_some(OfficialLinkProperty { link_id, value })
        })
        .collect())
}

/// Reads a `tn-ro:RoadSurfaceCategory` collection.
pub fn parse_surface_category_gml(xml: &str) -> Result<Vec<OfficialLinkProperty<OfficialSurface>>> {
    parse_single_value_gml(xml, LocalTag::ROAD_SURFACE_CATEGORY, |node| {
        inline_href(node, "surfaceCategory").and_then(|value| match value.as_str() {
            "paved" => Some(OfficialSurface::Paved),
            "unpaved" => Some(OfficialSurface::Unpaved),
            _ => None,
        })
    })
}

/// Reads a `tn-ro:FormOfWay` collection.
pub fn parse_form_of_way_gml(xml: &str) -> Result<Vec<OfficialLinkProperty<OfficialFormOfWay>>> {
    parse_single_value_gml(xml, LocalTag::FORM_OF_WAY, |node| {
        inline_href(node, "formOfWay").and_then(|value| OfficialFormOfWay::from_code_list(&value))
    })
}

/// Reads a `tn-ro:FunctionalRoadClass` collection.
pub fn parse_functional_class_gml(xml: &str) -> Result<Vec<OfficialLinkProperty<OfficialRoadClass>>> {
    parse_single_value_gml(xml, LocalTag::FUNCTIONAL_ROAD_CLASS, |node| {
        inline_href(node, "functionalRoadClass")
            .and_then(|value| OfficialRoadClass::from_code_list(&value))
    })
}

/// Reads a `tn-ro:Road` collection into `(link id, road name)` pairs.
///
/// The name belongs to the road, and the road lists the links it is made of: that list is how a
/// link learns the street name it belongs to. The IGN service cannot be asked for this layer by
/// box (it answers 502 after a minute), so a Spanish build leaves `name` empty and matches on
/// geometry and hierarchy alone.
pub fn parse_road_names_gml(xml: &str) -> Result<Vec<(String, String)>> {
    let doc = parse_document(xml)?;
    let mut names = Vec::new();
    for road in doc.descendants().filter(|n| LocalTag::ROAD.matches(n)) {
        let Some(name) = road
            .descendants()
            .filter(|n| LocalTag::GN_TEXT.matches(n))
            .find_map(|n| n.text())
            .map(|text| text.trim().to_string())
            .filter(|text| !text.is_empty())
        else {
            continue;
        };
        for link in road.descendants().filter(|n| LocalTag::LINK.matches(n)) {
            if let Some(link_id) = link
                .attribute(("http://www.w3.org/1999/xlink", "href"))
                .and_then(link_id_from_href)
            {
                names.push((link_id.to_string(), name.clone()));
            }
        }
    }
    Ok(names)
}

/// Local names of the elements this module reads, so the checks do not depend on prefixes.
struct LocalTag(&'static str);

impl LocalTag {
    const ROAD_LINK: Self = Self("RoadLink");
    const NUMBER_OF_LANES: Self = Self("NumberOfLanes");
    const ROAD_SURFACE_CATEGORY: Self = Self("RoadSurfaceCategory");
    const FORM_OF_WAY: Self = Self("FormOfWay");
    const FUNCTIONAL_ROAD_CLASS: Self = Self("FunctionalRoadClass");
    const ROAD: Self = Self("Road");
    const LINK: Self = Self("link");
    const ELEMENT: Self = Self("element");
    const LINE_STRING: Self = Self("LineString");
    const POS_LIST: Self = Self("posList");
    const GN_TEXT: Self = Self("text");

    fn matches(&self, node: &Node) -> bool {
        node.tag_name().name() == self.0
    }
}

fn parse_document(xml: &str) -> Result<Document<'_>> {
    Document::parse(xml).map_err(|e| GeoError::ParseError(format!("invalid INSPIRE GML: {e}")))
}

/// Reads the geometry of a `tn-ro:RoadLink` as `[lat, lon]` pairs.
fn parse_centreline(node: Node) -> Vec<[f64; 2]> {
    let mut points = Vec::new();
    for line in node
        .descendants()
        .filter(|n| LocalTag::LINE_STRING.matches(n))
    {
        let lat_lon_first = line
            .attribute("srsName")
            .is_none_or(|crs| !crs.contains(CRS84_HINT));
        for pos_list in line
            .descendants()
            .filter(|n| LocalTag::POS_LIST.matches(n))
        {
            let Some(text) = pos_list.text() else {
                continue;
            };
            let values: Vec<f64> = text
                .split_whitespace()
                .filter_map(|raw| raw.parse::<f64>().ok())
                .collect();
            // A 3D centre line interleaves the height, which is not used here.
            let stride = if values.len().is_multiple_of(3) && !values.len().is_multiple_of(2) {
                3
            } else {
                2
            };
            for pair in values.chunks_exact(stride) {
                let (a, b) = (pair[0], pair[1]);
                points.push(if lat_lon_first { [a, b] } else { [b, a] });
            }
        }
    }
    points
}

fn parse_single_value_gml<T>(
    xml: &str,
    feature: LocalTag,
    read: impl Fn(Node) -> Option<T>,
) -> Result<Vec<OfficialLinkProperty<T>>> {
    let doc = parse_document(xml)?;
    let mut out: Vec<OfficialLinkProperty<T>> = Vec::new();
    for node in doc.descendants().filter(|n| feature.matches(n)) {
        let (Some(link_id), Some(value)) = (referenced_link(node), read(node)) else {
            continue;
        };
        if !out.iter().any(|existing| existing.link_id == link_id) {
            out.push(OfficialLinkProperty { link_id, value });
        }
    }
    Ok(out)
}

/// Link a free-standing property object points at, whether it is inline or an association.
fn referenced_link(node: Node) -> Option<String> {
    node.descendants()
        .filter(|n| LocalTag::ELEMENT.matches(n))
        .find_map(|element| {
            element
                .attribute(("http://www.w3.org/1999/xlink", "href"))
                .and_then(link_id_from_href)
                .map(str::to_string)
        })
}

/// GML identifier at the end of a `GetFeatureById` reference.
fn link_id_from_href(href: &str) -> Option<&str> {
    if let Some((_, fragment)) = href.rsplit_once('#') {
        return Some(fragment).filter(|fragment| !fragment.is_empty());
    }
    href.rsplit_once("ID=")
        .map(|(_, id)| id)
        .filter(|id| !id.is_empty())
}

/// Trailing digits of an identifier, the number shared by a link and its property objects.
fn link_number(id: &str) -> Option<&str> {
    let start = id
        .char_indices()
        .rev()
        .take_while(|(_, ch)| ch.is_ascii_digit())
        .last()
        .map(|(index, _)| index)?;
    Some(&id[start..])
}

/// Text of the first non-nil element named `name`, so a `xsi:nil` attribute is "absent", not empty.
fn inline_text(node: Node, name: &str) -> Option<String> {
    node.descendants()
        .filter(|child| child.tag_name().name() == name && !is_nil(*child))
        .find_map(|child| child.text().map(|text| text.trim().to_string()))
        .filter(|text| !text.is_empty())
}

/// Code list value referenced by the first non-nil element named `name`.
fn inline_href(node: Node, name: &str) -> Option<String> {
    node.descendants()
        .filter(|child| child.tag_name().name() == name && !is_nil(*child))
        .find_map(|child| child.attribute(("http://www.w3.org/1999/xlink", "href")))
        .map(|href| {
            href.rsplit('/')
                .next()
                .unwrap_or(href)
                .trim()
                .to_string()
        })
}

fn is_nil(node: Node) -> bool {
    node.attribute(("http://www.w3.org/2001/XMLSchema-instance", "nil"))
        .is_some_and(|value| value.trim().eq_ignore_ascii_case("true"))
}

/// Widths and other decimal measures may come with a unit suffix or a decimal comma.
fn parse_decimal(raw: &str) -> Option<f32> {
    numeric_prefix(raw)
        .parse::<f32>()
        .ok()
        .filter(|value| *value > 0.0)
}

/// Speed limits come in km/h; miles per hour are the only other unit an INSPIRE service uses.
fn parse_speed(raw: &str) -> Option<u16> {
    let value = numeric_prefix(raw)
        .parse::<f32>()
        .ok()
        .filter(|value| *value > 0.0)?;
    let kmh = if raw.to_ascii_lowercase().contains("mph") {
        value * 1.609_344
    } else {
        value
    };
    Some(kmh.round().clamp(1.0, 400.0) as u16)
}

/// Digits of a measure, stopping at the unit (`6.6 m`, `70 km/h`, `3,5`) with the comma fixed.
fn numeric_prefix(raw: &str) -> String {
    raw.trim()
        .chars()
        .take_while(|ch| ch.is_ascii_digit() || *ch == '.' || *ch == ',')
        .collect::<String>()
        .replace(',', ".")
}

/// Tile of the photo grid the network is asked by: the same tiles the build already caches.
pub const ROADLINK_GRID_LEVEL: u8 = 14;

/// Requests are spaced out: the service is public and has no published quota.
pub const ROADLINK_MIN_INTERVAL: Duration = Duration::from_millis(800);

/// A hung tile must not eat the build's time: it is one request, and there are many tiles.
///
/// The service intermittently stops answering a query and only closes the connection a minute
/// later, so the client gives up well before that and tries again.
pub const ROADLINK_REQUEST_MAX_TIME: Duration = Duration::from_secs(20);

/// Total time a build may spend on the official network.
///
/// It is a bonus on top of OSM: a slow service leaves the track as it would have been without it,
/// instead of multiplying the build's duration.
pub const ROADLINK_BUILD_BUDGET: Duration = Duration::from_secs(120);

/// A service that fails this many times in a row is treated as unavailable for this build.
const MAX_CONSECUTIVE_FAILURES: usize = 3;

/// Shortest digit block asked to the property layers: shorter answers grow into megabytes.
const PROPERTY_PREFIX_MIN_DIGITS: usize = 5;

/// Longest digit block asked: the link number shares its head with the whole map sheet.
const PROPERTY_PREFIX_MAX_DIGITS: usize = 8;

const GML_OUTPUT_FORMAT: &str = "application%2Fgml%2Bxml%3B+version%3D3.2";

/// One thematic layer that a network may publish as free-standing objects.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum PropertyLayer {
    Lanes,
    Surface,
    FormOfWay,
    Class,
}

impl PropertyLayer {
    const ALL: [Self; 4] = [
        Self::Lanes,
        Self::Surface,
        Self::FormOfWay,
        Self::Class,
    ];

    fn type_name(self) -> &'static str {
        match self {
            Self::Lanes => "tn-ro:NumberOfLanes",
            Self::Surface => "tn-ro:RoadSurfaceCategory",
            Self::FormOfWay => "tn-ro:FormOfWay",
            Self::Class => "tn-ro:FunctionalRoadClass",
        }
    }

    fn cache_tag(self) -> &'static str {
        match self {
            Self::Lanes => "lanes",
            Self::Surface => "surface",
            Self::FormOfWay => "form",
            Self::Class => "class",
        }
    }
}

/// On-disk copy of the GML already answered, one file per tile and per property block.
#[derive(Debug, Clone)]
pub struct IgnRoadLinkCache {
    dir: PathBuf,
}

impl IgnRoadLinkCache {
    /// Cache under `<root>/roadlink`, next to the orthophoto and Overpass caches.
    pub fn new(root: impl Into<PathBuf>) -> Self {
        Self {
            dir: root.into().join("roadlink"),
        }
    }

    /// Folder holding the `.gml` copies, for the journal and for the user to find it.
    pub fn dir(&self) -> &Path {
        &self.dir
    }

    fn path(&self, key: &str) -> PathBuf {
        self.dir.join(format!("{key}.gml"))
    }

    fn read(&self, key: &str) -> Option<String> {
        fs::read_to_string(self.path(key)).ok()
    }

    fn write(&self, key: &str, body: &str) -> Result<()> {
        write_file_atomic(&self.dir, &self.path(key), body.as_bytes())
    }
}

/// What one build got from the official network, with the numbers the journal reports.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct OfficialRoadFetch {
    pub links: Vec<OfficialRoadLink>,
    /// Grid tiles the box was split into.
    pub tiles: usize,
    /// Requests that actually went out.
    pub requests: usize,
    /// Answers read from the disk cache.
    pub cache_hits: usize,
    /// Distinct digit blocks asked to the property layers.
    pub property_blocks: usize,
    /// Why there is nothing (or less than all) to use, when that is the case.
    pub failure: Option<String>,
}

impl OfficialRoadFetch {
    /// Whether the network answered at all.
    pub fn is_empty(&self) -> bool {
        self.links.is_empty()
    }

    /// Links carrying at least one thematic attribute.
    pub fn links_with_attributes(&self) -> usize {
        self.links.iter().filter(|link| link.has_attributes()).count()
    }
}

/// Client for the INSPIRE Transport Networks WFS of Spain's IGN.
///
/// Asks by tile of the photo grid, caches every answer on disk and degrades to "no official data"
/// instead of failing: the build goes on with OSM alone and the journal says why.
pub struct IgnRoadLinkClient {
    base_url: String,
    transport: Arc<dyn HttpTransport>,
    cache: IgnRoadLinkCache,
    sleeper: Arc<dyn Sleeper>,
    min_interval: Duration,
    max_time: Duration,
    budget: Duration,
}

impl IgnRoadLinkClient {
    /// Production client: system `curl`, spaced requests and the user's cache folder.
    pub fn new(cache_root: impl Into<PathBuf>) -> Self {
        Self::with_transport(
            IgnRoadLinkCache::new(cache_root),
            Arc::new(CurlHttpTransport {
                max_time: ROADLINK_REQUEST_MAX_TIME,
                ..CurlHttpTransport::default()
            }),
            Arc::new(ThreadSleeper),
            ROADLINK_MIN_INTERVAL,
        )
    }

    /// Client with an injected transport and sleeper, for tests and offline simulation.
    pub fn with_transport(
        cache: IgnRoadLinkCache,
        transport: Arc<dyn HttpTransport>,
        sleeper: Arc<dyn Sleeper>,
        min_interval: Duration,
    ) -> Self {
        Self {
            base_url: IGN_ROADLINK_WFS_URL.to_string(),
            transport,
            cache,
            sleeper,
            min_interval,
            max_time: ROADLINK_REQUEST_MAX_TIME,
            budget: ROADLINK_BUILD_BUDGET,
        }
    }

    /// Shortens (or lengthens) the time this client may spend on the network.
    pub fn with_budget(mut self, budget: Duration) -> Self {
        self.budget = budget;
        self
    }

    /// Cache the client reads and writes.
    pub fn cache(&self) -> &IgnRoadLinkCache {
        &self.cache
    }

    /// Road links of `bbox`, with every property the service publishes for them.
    pub fn fetch_bbox(&self, bbox: &BoundingBox, allow_network: bool) -> OfficialRoadFetch {
        let tiles = ortho_grid_tiles_covering(bbox, ROADLINK_GRID_LEVEL);
        let mut fetch = OfficialRoadFetch {
            tiles: tiles.len(),
            ..OfficialRoadFetch::default()
        };
        let deadline = Instant::now() + self.budget;
        let mut failures = 0_usize;
        let mut links: Vec<OfficialRoadLink> = Vec::new();
        let mut out_of_time = false;

        for tile in &tiles {
            if Instant::now() >= deadline {
                out_of_time = true;
                break;
            }
            let key = format!("links_g{}_{}_{}", tile.level, tile.x, tile.y);
            let url = self.links_url(tile);
            match self.fetch_text(&key, &url, allow_network, deadline, &mut fetch) {
                Ok(Some(xml)) => {
                    failures = 0;
                    match parse_roadlink_gml(&xml) {
                        Ok(mut parsed) => links.append(&mut parsed),
                        Err(error) => {
                            fetch.failure.get_or_insert_with(|| {
                                format!(
                                    "GML del tramo g{}_{}_{} ilegible: {error}",
                                    tile.level, tile.x, tile.y
                                )
                            });
                        }
                    }
                }
                Ok(None) => {
                    fetch
                        .failure
                        .get_or_insert_with(|| "sin red y sin tramos en caché".to_string());
                }
                Err(reason) => {
                    failures += 1;
                    fetch.failure.get_or_insert(reason);
                    if failures >= MAX_CONSECUTIVE_FAILURES {
                        break;
                    }
                }
            }
        }

        if !links.is_empty() {
            // A link on a tile edge comes back from both tiles: keep it once.
            let mut seen: HashSet<String> = HashSet::new();
            links.retain(|link| seen.insert(link.id.clone()));
            let blocks = property_prefixes(&links);
            fetch.property_blocks = blocks.len();
            let mut layer_failures = failures;
            for block in &blocks {
                if layer_failures >= MAX_CONSECUTIVE_FAILURES || out_of_time {
                    break;
                }
                for layer in PropertyLayer::ALL {
                    if Instant::now() >= deadline {
                        out_of_time = true;
                        break;
                    }
                    let key = format!("{}_{}", layer.cache_tag(), block);
                    let url = self.property_url(layer, block);
                    match self.fetch_text(&key, &url, allow_network, deadline, &mut fetch) {
                        Ok(Some(xml)) => {
                            layer_failures = 0;
                            apply_property_layer(&mut links, layer, &xml);
                        }
                        Ok(None) => {}
                        Err(reason) => {
                            layer_failures += 1;
                            fetch.failure.get_or_insert(reason);
                            if layer_failures >= MAX_CONSECUTIVE_FAILURES {
                                break;
                            }
                        }
                    }
                }
            }
        }

        if out_of_time {
            fetch.failure.get_or_insert_with(|| {
                format!(
                    "se agotaron los {} s de presupuesto para la red oficial",
                    self.budget.as_secs()
                )
            });
        }
        fetch.links = links;
        fetch
    }

    fn links_url(&self, tile: &OrthoGridTile) -> String {
        let bbox = tile
            .bbox()
            .map(|bbox| {
                format!(
                    "&BBOX={:.6},{:.6},{:.6},{:.6},EPSG:4326",
                    bbox.min_lon, bbox.min_lat, bbox.max_lon, bbox.max_lat
                )
            })
            .unwrap_or_default();
        format!(
            "{}?SERVICE=WFS&VERSION=2.0.0&REQUEST=GetFeature&TYPENAMES=tn-ro:RoadLink{bbox}&OUTPUTFORMAT={GML_OUTPUT_FORMAT}",
            self.base_url
        )
    }

    /// Property layers carry no geometry, so they are asked by the digit block their objects share.
    fn property_url(&self, layer: PropertyLayer, block: &str) -> String {
        let filter = format!(
            "<fes:Filter xmlns:fes=\"http://www.opengis.net/fes/2.0\" \
             xmlns:net=\"http://inspire.ec.europa.eu/schemas/net/4.0\" \
             xmlns:base=\"http://inspire.ec.europa.eu/schemas/base/3.3\">\
             <fes:PropertyIsLike wildCard=\"%\" singleChar=\"_\" escapeChar=\"!\">\
             <fes:ValueReference>net:inspireId/base:Identifier/base:localId</fes:ValueReference>\
             <fes:Literal>%{block}%</fes:Literal>\
             </fes:PropertyIsLike></fes:Filter>"
        );
        format!(
            "{}?SERVICE=WFS&VERSION=2.0.0&REQUEST=GetFeature&TYPENAMES={}&FILTER={}&OUTPUTFORMAT={GML_OUTPUT_FORMAT}",
            self.base_url,
            layer.type_name(),
            urlencoding::encode(&filter)
        )
    }

    /// Body for `key`: the cached copy when there is one, the network when allowed, nothing else.
    ///
    /// A request the service drops is retried once, because it drops them often; the retry also
    /// has to fit in the build's budget.
    fn fetch_text(
        &self,
        key: &str,
        url: &str,
        allow_network: bool,
        deadline: Instant,
        fetch: &mut OfficialRoadFetch,
    ) -> std::result::Result<Option<String>, String> {
        if let Some(cached) = self.cache.read(key) {
            fetch.cache_hits += 1;
            return Ok(Some(cached));
        }
        if !allow_network {
            return Ok(None);
        }
        let mut attempt = 0;
        loop {
            attempt += 1;
            let result = self.request_once(key, url, fetch);
            let retry = result.is_err() && attempt < 2 && Instant::now() < deadline;
            if !retry {
                return result;
            }
            self.sleeper.sleep(self.min_interval * 2);
        }
    }

    fn request_once(
        &self,
        key: &str,
        url: &str,
        fetch: &mut OfficialRoadFetch,
    ) -> std::result::Result<Option<String>, String> {
        self.sleeper.sleep(self.min_interval);
        fetch.requests += 1;
        let response = self
            .transport
            .request_within(HttpMethod::Get, url, None, &[], self.max_time)
            .map_err(|error| format!("servicio no disponible ({error})"))?;
        if !(200..300).contains(&response.status) {
            return Err(format!(
                "el servicio respondió {} en {}",
                response.status,
                key
            ));
        }
        let Ok(body) = String::from_utf8(response.body) else {
            return Err(format!("respuesta no UTF-8 en {key}"));
        };
        if body.contains("ExceptionReport") {
            return Err(format!("el servicio devolvió una excepción en {key}"));
        }
        let _ = self.cache.write(key, &body);
        Ok(Some(body))
    }
}

impl VectorProvider for IgnRoadLinkClient {
    type Feature = OfficialRoadLink;

    fn id(&self) -> &str {
        IGN_ROADLINK_PROVIDER_ID
    }

    /// The network is Spain's national one, so the box has to fall in the country's manifest.
    fn supports_bbox(&self, bbox: &BoundingBox) -> bool {
        spain_coverage().is_some_and(|coverage| coverage.supports_bbox(bbox))
    }

    /// The same fetch the build does, as a plain feature list. A box the network covers with no
    /// link is an empty answer; a service that could not answer is an error, not an empty one.
    fn fetch_features(&self, bbox: &BoundingBox) -> Result<Vec<OfficialRoadLink>> {
        let fetch = self.fetch_bbox(bbox, true);
        match fetch.failure {
            Some(reason) if fetch.links.is_empty() => Err(GeoError::HttpError {
                status: None,
                url: self.base_url.clone(),
                message: reason,
            }),
            _ => Ok(fetch.links),
        }
    }
}

/// Country whose coverage the official network follows, read from its manifest so the client keeps
/// no second copy of the box.
const IGN_ROADLINK_COUNTRY_MANIFEST: &str = "spain-ign";

fn spain_coverage() -> Option<&'static CoverageSpec> {
    static COVERAGE: OnceLock<Option<CoverageSpec>> = OnceLock::new();
    COVERAGE
        .get_or_init(|| {
            load_builtin_manifests()
                .ok()?
                .into_iter()
                .find(|manifest| manifest.id == IGN_ROADLINK_COUNTRY_MANIFEST)
                .map(|manifest| manifest.coverage)
        })
        .as_ref()
}

/// Digit blocks to ask the property layers for: the head shared by the link numbers of the box.
fn property_prefixes(links: &[OfficialRoadLink]) -> Vec<String> {
    let mut blocks: Vec<String> = Vec::new();
    for number in links.iter().filter_map(OfficialRoadLink::number) {
        let block = number.chars().take(PROPERTY_PREFIX_MAX_DIGITS).collect::<String>();
        if block.len() < PROPERTY_PREFIX_MIN_DIGITS {
            continue;
        }
        if !blocks.contains(&block) {
            blocks.push(block);
        }
    }
    blocks
}

fn apply_property_layer(links: &mut [OfficialRoadLink], layer: PropertyLayer, xml: &str) {
    match layer {
        PropertyLayer::Lanes => {
            if let Ok(objects) = parse_number_of_lanes_gml(xml) {
                for object in objects {
                    if let Some(link) = links.iter_mut().find(|link| link.id == object.link_id) {
                        link.lanes.get_or_insert(object.value);
                    }
                }
            }
        }
        PropertyLayer::Surface => {
            if let Ok(objects) = parse_surface_category_gml(xml) {
                for object in objects {
                    if let Some(link) = links.iter_mut().find(|link| link.id == object.link_id) {
                        link.surface.get_or_insert(object.value);
                    }
                }
            }
        }
        PropertyLayer::FormOfWay => {
            if let Ok(objects) = parse_form_of_way_gml(xml) {
                for object in objects {
                    if let Some(link) = links.iter_mut().find(|link| link.id == object.link_id) {
                        link.form_of_way.get_or_insert(object.value);
                    }
                }
            }
        }
        PropertyLayer::Class => {
            if let Ok(objects) = parse_functional_class_gml(xml) {
                for object in objects {
                    if let Some(link) = links.iter_mut().find(|link| link.id == object.link_id) {
                        link.class.get_or_insert(object.value);
                    }
                }
            }
        }
    }
}

/// How far an OSM road may be from the official centre line and still be the same road.
pub const MATCH_MAX_DISTANCE_URBAN_M: f64 = 25.0;

/// Same, outside built-up areas, where digitising is coarser.
pub const MATCH_MAX_DISTANCE_RURAL_M: f64 = 50.0;

/// Beyond this angle the two lines cross rather than run together.
pub const MATCH_MAX_ANGLE_DEG: f64 = 30.0;

/// Step at which a way is sampled to vote for the links it runs over.
const MATCH_SAMPLE_STEP_M: f64 = 10.0;

/// What one matching pass took from the official network, for the run journal.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct OfficialMatchSummary {
    /// Official links handed to the matcher.
    pub links: usize,
    /// Drivable OSM ways considered.
    pub ways: usize,
    /// Ways that got at least one official link.
    pub matched_ways: usize,
    /// Ways whose lane count came from the network.
    pub lanes: usize,
    /// Ways whose width came from the network.
    pub width: usize,
    /// Ways whose surface came from the network.
    pub surface: usize,
    /// Ways whose speed limit came from the network.
    pub speed_limit: usize,
}

impl OfficialMatchSummary {
    /// Fields actually taken from the network, all ways together.
    pub fn filled_fields(&self) -> usize {
        self.lanes + self.width + self.surface + self.speed_limit
    }

    /// Whether anything at all was used, which is what the attribution has to mention.
    pub fn is_used(&self) -> bool {
        self.filled_fields() > 0
    }
}

/// One official link with its geometry projected to local meters, ready to be compared.
struct ProjectedLink<'a> {
    link: &'a OfficialRoadLink,
    points: Vec<[f64; 2]>,
    bounds: [f64; 4],
    direction: [f64; 2],
}

/// Completes the OSM ways with what the official network knows and OpenStreetMap does not.
///
/// Candidates are the links within [`MATCH_MAX_DISTANCE_URBAN_M`] (built-up) or
/// [`MATCH_MAX_DISTANCE_RURAL_M`] of the way and running in the same direction; the difference in
/// name, reference and hierarchy only orders them. A way that runs over several links takes each
/// attribute from the link covering most of it, and nothing is ever written over an OSM value.
pub fn apply_official_road_links(
    osm: &mut OsmData,
    links: &[OfficialRoadLink],
    proj: &LocalProjection,
) -> OfficialMatchSummary {
    let projected: Vec<ProjectedLink<'_>> = links
        .iter()
        .filter_map(|link| project_link(link, proj))
        .collect();
    let mut summary = OfficialMatchSummary {
        links: projected.len(),
        ..OfficialMatchSummary::default()
    };
    if projected.is_empty() {
        return summary;
    }

    for way in osm.ways.iter_mut() {
        if way.coords.len() < 2 || !way.highway.is_drivable() {
            continue;
        }
        summary.ways += 1;
        let max_distance = if way.highway == HighwayKind::Residential {
            MATCH_MAX_DISTANCE_URBAN_M
        } else {
            MATCH_MAX_DISTANCE_RURAL_M
        };
        let samples = resample(&way.coords, MATCH_SAMPLE_STEP_M);
        if samples.is_empty() {
            continue;
        }
        let way_bounds = bounds_of(&way.coords);
        let way_direction = direction_of(&way.coords);

        let candidates: Vec<&ProjectedLink<'_>> = projected
            .iter()
            .filter(|link| {
                boxes_within(way_bounds, link.bounds, max_distance)
                    && angle_between(way_direction, link.direction) <= MATCH_MAX_ANGLE_DEG
                    && clipped_mean_distance(&samples, &link.points, max_distance).is_some()
            })
            .collect();
        if candidates.is_empty() {
            continue;
        }
        summary.matched_ways += 1;

        // Every sample votes for the nearest candidate: the longest stretch decides.
        let mut votes = vec![0_usize; candidates.len()];
        for sample in &samples {
            let nearest = candidates
                .iter()
                .enumerate()
                .min_by(|(_, a), (_, b)| {
                    distance_to_polyline(*sample, &a.points)
                        .total_cmp(&distance_to_polyline(*sample, &b.points))
                })
                .map(|(index, _)| index);
            if let Some(index) = nearest {
                votes[index] += 1;
            }
        }

        let mut fields: Vec<OfficialRoadField> = Vec::new();
        if way.lanes.is_none() {
            if let Some(lanes) = majority(&candidates, &votes, samples.len(), |link| link.link.lanes)
            {
                way.lanes = Some(lanes);
                fields.push(OfficialRoadField::Lanes);
                summary.lanes += 1;
            }
        }
        if way.width_m.is_none() {
            if let Some(width) = majority(&candidates, &votes, samples.len(), |link| {
                link.link.width_m
            }) {
                way.width_m = Some(width);
                fields.push(OfficialRoadField::Width);
                summary.width += 1;
            }
        }
        if !way.tags.contains_key("surface") {
            if let Some(surface) = majority(&candidates, &votes, samples.len(), |link| {
                link.link.surface
            }) {
                way.surface_type = match surface {
                    OfficialSurface::Paved => SurfaceType::Asphalt,
                    OfficialSurface::Unpaved => SurfaceType::Dirt,
                };
                fields.push(OfficialRoadField::Surface);
                summary.surface += 1;
            }
        }
        if way.maxspeed_kmh.is_none() {
            if let Some(speed) = majority(&candidates, &votes, samples.len(), |link| {
                link.link.speed_limit_kmh
            }) {
                way.maxspeed_kmh = Some(speed);
                fields.push(OfficialRoadField::SpeedLimit);
                summary.speed_limit += 1;
            }
        }

        if fields.is_empty() {
            continue;
        }
        let mut order: Vec<usize> = (0..candidates.len()).collect();
        order.sort_by(|a, b| {
            votes[*b]
                .cmp(&votes[*a])
                .then_with(|| {
                    candidate_score(candidates[*a], way.name.as_deref(), way.tags.get("ref").map(String::as_str))
                        .total_cmp(&candidate_score(
                            candidates[*b],
                            way.name.as_deref(),
                            way.tags.get("ref").map(String::as_str),
                        ))
                })
        });
        osm.official_roads.push(OfficialRoadWayInfo {
            way_id: way.id,
            provider: IGN_ROADLINK_PROVIDER_ID.to_string(),
            link_ids: order
                .into_iter()
                .filter(|index| votes[*index] > 0)
                .map(|index| candidates[index].link.id.clone())
                .collect(),
            fields,
        });
    }

    summary
}

fn project_link<'a>(link: &'a OfficialRoadLink, proj: &LocalProjection) -> Option<ProjectedLink<'a>> {
    let points: Vec<[f64; 2]> = link
        .geometry
        .iter()
        .map(|[lat, lon]| proj.project(*lat, *lon))
        .collect();
    if points.len() < 2 {
        return None;
    }
    Some(ProjectedLink {
        link,
        bounds: bounds_of(&points),
        direction: direction_of(&points),
        points,
    })
}

/// Points of a polyline every `step` metres, ends included.
fn resample(points: &[[f64; 2]], step: f64) -> Vec<[f64; 2]> {
    let mut out = Vec::new();
    for window in points.windows(2) {
        let (start, end) = (window[0], window[1]);
        let length = ((end[0] - start[0]).squared() + (end[1] - start[1]).squared()).sqrt();
        let pieces = (length / step).ceil().max(1.0) as usize;
        for index in 0..pieces {
            let t = index as f64 / pieces as f64;
            out.push([
                start[0] + (end[0] - start[0]) * t,
                start[1] + (end[1] - start[1]) * t,
            ]);
        }
    }
    if let Some(last) = points.last() {
        out.push(*last);
    }
    out
}

fn bounds_of(points: &[[f64; 2]]) -> [f64; 4] {
    let mut bounds = [f64::INFINITY, f64::INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY];
    for [x, z] in points {
        bounds[0] = bounds[0].min(*x);
        bounds[1] = bounds[1].min(*z);
        bounds[2] = bounds[2].max(*x);
        bounds[3] = bounds[3].max(*z);
    }
    bounds
}

/// Whether two boxes are closer than `slack` metres in both axes.
fn boxes_within(a: [f64; 4], b: [f64; 4], slack: f64) -> bool {
    a[0] - slack <= b[2] && b[0] - slack <= a[2] && a[1] - slack <= b[3] && b[1] - slack <= a[3]
}

/// Overall heading of a polyline, from its first to its last point.
fn direction_of(points: &[[f64; 2]]) -> [f64; 2] {
    let (first, last) = (points[0], points[points.len() - 1]);
    normalize([last[0] - first[0], last[1] - first[1]])
}

fn normalize(vector: [f64; 2]) -> [f64; 2] {
    let length = (vector[0] * vector[0] + vector[1] * vector[1]).sqrt();
    if length <= f64::EPSILON {
        [1.0, 0.0]
    } else {
        [vector[0] / length, vector[1] / length]
    }
}

/// Angle between two headings in degrees, folded to `[0, 90]` because a road has no direction.
fn angle_between(a: [f64; 2], b: [f64; 2]) -> f64 {
    let dot = (a[0] * b[0] + a[1] * b[1]).clamp(-1.0, 1.0);
    let degrees = dot.acos().to_degrees();
    degrees.min(180.0 - degrees)
}

/// Distance from a point to the closest point of a polyline.
fn distance_to_polyline(point: [f64; 2], points: &[[f64; 2]]) -> f64 {
    points
        .windows(2)
        .map(|window| distance_to_segment(point, window[0], window[1]))
        .fold(f64::INFINITY, f64::min)
}

fn distance_to_segment(point: [f64; 2], start: [f64; 2], end: [f64; 2]) -> f64 {
    let (dx, dz) = (end[0] - start[0], end[1] - start[1]);
    let length_sq = dx * dx + dz * dz;
    if length_sq <= f64::EPSILON {
        let (px, pz) = (point[0] - start[0], point[1] - start[1]);
        return (px * px + pz * pz).sqrt();
    }
    let t = (((point[0] - start[0]) * dx + (point[1] - start[1]) * dz) / length_sq).clamp(0.0, 1.0);
    let (cx, cz) = (start[0] + dx * t, start[1] + dz * t);
    let (px, pz) = (point[0] - cx, point[1] - cz);
    (px * px + pz * pz).sqrt()
}

/// Mean distance over the stretch where the way and the link actually run together.
///
/// A way crosses several links, so the distance is measured on the clipped part; a link that only
/// touches a corner of the way is not a candidate at all.
fn clipped_mean_distance(
    samples: &[[f64; 2]],
    link: &[[f64; 2]],
    max_distance: f64,
) -> Option<f64> {
    let mut total = 0.0;
    let mut near = 0_usize;
    for sample in samples {
        let distance = distance_to_polyline(*sample, link);
        if distance <= max_distance {
            total += distance;
            near += 1;
        }
    }
    // A tenth of the way is the least that can be called "the same road".
    if near * 10 < samples.len() {
        return None;
    }
    Some(total / near as f64)
}

/// Value covering most of the way, among the links that carry it.
///
/// Ties and values that only cover a corner of the way are left out: guessing here is worse than
/// keeping what OSM already says.
fn majority<T: Copy + PartialEq>(
    candidates: &[&ProjectedLink<'_>],
    votes: &[usize],
    total_samples: usize,
    value_of: impl Fn(&ProjectedLink<'_>) -> Option<T>,
) -> Option<T> {
    let mut best: Option<(T, usize)> = None;
    let mut covered = 0_usize;
    for (index, candidate) in candidates.iter().enumerate() {
        let Some(value) = value_of(candidate) else {
            continue;
        };
        let weight = votes.get(index).copied().unwrap_or(0);
        if weight == 0 {
            continue;
        }
        covered += weight;
        if best.is_none_or(|(_, top)| weight > top) {
            best = Some((value, weight));
        }
    }
    let (value, weight) = best?;
    (weight * 2 >= covered && covered * 2 >= total_samples).then_some(value)
}

/// Orders two equally close links: the one that shares the way's name or reference goes first.
fn candidate_score(link: &ProjectedLink<'_>, way_name: Option<&str>, way_ref: Option<&str>) -> f64 {
    let Some(official_name) = link.link.name.as_deref() else {
        return f64::INFINITY;
    };
    let official_tokens = tokens(official_name);
    let mut score = 0.0_f64;
    if let Some(name) = way_name {
        let way_tokens = tokens(name);
        if !way_tokens.is_empty() && !official_tokens.is_empty() {
            let shared = way_tokens.intersection(&official_tokens).count() as f64;
            let all = way_tokens.union(&official_tokens).count() as f64;
            score -= shared / all;
        }
    }
    if let Some(reference) = way_ref {
        let reference = reference.trim().to_ascii_uppercase();
        if !reference.is_empty() && official_name.to_ascii_uppercase().contains(&reference) {
            score -= 1.0;
        }
    }
    score
}

fn tokens(text: &str) -> HashSet<String> {
    text.split(|ch: char| !ch.is_alphanumeric())
        .filter(|token| token.len() > 2)
        .map(|token| token.to_ascii_uppercase())
        .collect()
}
