// SPDX-License-Identifier: AGPL-3.0-or-later

//! Core geometric primitives, road/building input models, terrain sampler trait,
//! and solver error types for `terracorsa-road-solver`.

use std::collections::BTreeMap;
use std::fmt;

/// 2D horizontal coordinate in local tangent-plane meters (`+X` East, `+Z` North/South).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Point2 {
    pub x: f64,
    pub z: f64,
}

impl Point2 {
    #[inline]
    pub const fn new(x: f64, z: f64) -> Self {
        Self { x, z }
    }

    #[inline]
    pub fn dist_sq(self, other: Self) -> f64 {
        let dx = self.x - other.x;
        let dz = self.z - other.z;
        dx * dx + dz * dz
    }

    #[inline]
    pub fn dist(self, other: Self) -> f64 {
        self.dist_sq(other).sqrt()
    }

    #[inline]
    pub fn scale(self, s: f64) -> Self {
        Self::new(self.x * s, self.z * s)
    }

    #[inline]
    pub fn dot(self, other: Self) -> f64 {
        self.x * other.x + self.z * other.z
    }

    /// 2D signed cross product `a.x * b.z - a.z * b.x`.
    #[inline]
    pub fn cross(self, other: Self) -> f64 {
        self.x * other.z - self.z * other.x
    }

    #[inline]
    pub fn norm(self) -> f64 {
        (self.x * self.x + self.z * self.z).sqrt()
    }

    #[inline]
    pub fn normalized(self) -> Self {
        let n = self.norm();
        if n > 1e-12 {
            Self::new(self.x / n, self.z / n)
        } else {
            Self::new(1.0, 0.0)
        }
    }

    /// 90-degree right-hand perpendicular in XZ plane `(-z, x)`.
    #[inline]
    pub fn perp(self) -> Self {
        Self::new(-self.z, self.x)
    }

    #[inline]
    pub fn lerp(self, other: Self, t: f64) -> Self {
        Self::new(
            self.x + (other.x - self.x) * t,
            self.z + (other.z - self.z) * t,
        )
    }
}

impl std::ops::Add for Point2 {
    type Output = Self;

    #[inline]
    fn add(self, other: Self) -> Self {
        Self::new(self.x + other.x, self.z + other.z)
    }
}

impl std::ops::Sub for Point2 {
    type Output = Self;

    #[inline]
    fn sub(self, other: Self) -> Self {
        Self::new(self.x - other.x, self.z - other.z)
    }
}

impl From<[f64; 2]> for Point2 {
    fn from(v: [f64; 2]) -> Self {
        Self::new(v[0], v[1])
    }
}

impl From<Point2> for [f64; 2] {
    fn from(p: Point2) -> Self {
        [p.x, p.z]
    }
}

/// 3D point in local meters (`+X` East, `+Y` Up, `+Z` North/South).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Point3 {
    pub x: f64,
    pub y: f64,
    pub z: f64,
}

impl Point3 {
    #[inline]
    pub const fn new(x: f64, y: f64, z: f64) -> Self {
        Self { x, y, z }
    }

    #[inline]
    pub fn to_f32_array(self) -> [f32; 3] {
        [self.x as f32, self.y as f32, self.z as f32]
    }

    #[inline]
    pub fn xz(self) -> Point2 {
        Point2::new(self.x, self.z)
    }

    #[inline]
    pub fn dist(self, other: Self) -> f64 {
        let dx = self.x - other.x;
        let dy = self.y - other.y;
        let dz = self.z - other.z;
        (dx * dx + dy * dy + dz * dz).sqrt()
    }
}

/// Road classification derived from OSM `highway` tags.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum HighwayKind {
    Motorway,
    Primary,
    Secondary,
    Tertiary,
    Residential,
    Unclassified,
    Track,
    Raceway,
    Footway,
}

impl HighwayKind {
    /// Returns whether motorized vehicles can typically drive on this road kind.
    pub fn is_drivable(self) -> bool {
        !matches!(self, Self::Footway)
    }

    /// Returns whether this road kind is typically urban (flat camber, sidewalks).
    pub fn is_urban(self) -> bool {
        matches!(self, Self::Residential | Self::Footway)
    }

    /// Default total carriageway width in meters when OSM `width` is absent.
    ///
    /// Lane widths follow Spanish road practice (3.1-IC): 3,75 m on motorways, 3,50 m on primary
    /// roads, 3,25 m on secondary, 3,00 m on tertiary. An `unclassified` road outside a village is
    /// two-way, two 2,75 m lanes (5,5 m): the narrowest carriageway where two cars cross without
    /// leaving the asphalt, which is what real rural roads measure. A track gets 4,5 m for the
    /// same reason, at gravel scale: it is graded by machine and two vehicles pass on it, and a
    /// rally stage runs on that lane.
    pub fn default_width_m(self, lanes: u8) -> f32 {
        let lanes = lanes.max(1) as f32;
        match self {
            Self::Motorway => (lanes * 3.75).max(8.0),
            Self::Primary => (lanes * 3.5).max(7.0),
            Self::Secondary => (lanes * 3.25).max(6.5),
            Self::Tertiary => (lanes * 3.0).max(5.5),
            Self::Residential => (lanes * 2.85).max(5.5),
            Self::Unclassified => (lanes * 2.75).max(5.5),
            Self::Track => 4.5,
            Self::Raceway => (lanes * 5.0).max(10.0),
            Self::Footway => 2.0,
        }
    }

    /// Paved shoulder, on each side, that the road of this class carries inside its width.
    ///
    /// A conventional Spanish road is laid out with a paved shoulder (arcén) on both sides:
    /// 0,75 m on the basic network, 0,50 m on the comarcal one and 0,25 m on the local one (Norma
    /// 3.1-IC, sección transversal). It is part of [`Self::default_width_m`] and not extra width:
    /// what a class of road shows as asphalt does not change here, the band is only split into
    /// lanes and the paved strip beside them, which is where the edge line stops being painted.
    /// Streets, tracks and paths have none. The same numbers live in `core-geo`'s `HighwayKind`.
    pub fn default_paved_shoulder_m(self) -> f32 {
        match self {
            Self::Motorway => 1.0,
            Self::Primary => 0.75,
            Self::Secondary => 0.5,
            Self::Tertiary => 0.25,
            Self::Residential
            | Self::Unclassified
            | Self::Track
            | Self::Raceway
            | Self::Footway => 0.0,
        }
    }

    /// Widest lane a road of this class is laid out with, in meters.
    ///
    /// 3,50 m is the widest lane of the Spanish standards, so a carriageway measured wider than
    /// `lanes × 3,50 m` is not all lane: the rest is the shoulder. It is what keeps a road whose
    /// aerial photo measures 10 m from being modelled as two 5 m lanes.
    pub fn max_lane_width_m(self) -> f32 {
        3.5
    }

    /// Splits a paved width into `(lane band, paved shoulder of one side)`.
    ///
    /// The lanes never take more than a standard lane each, and the shoulder of the class is
    /// carved out of the same asphalt: a 6,50 m secondary road is two 2,75 m lanes with a 0,50 m
    /// paved shoulder on each side, and a 10 m one is two 3,50 m lanes with 1,50 m shoulders.
    /// `total_m` is the asphalt the evidence gives (tag, official network, aerial photo or the
    /// class default), so the outer edge of the paved band always lands on it.
    pub fn cross_section_m(self, lanes: u8, total_m: f32) -> (f32, f32) {
        let lanes = lanes.max(1) as f32;
        let shoulder = self.default_paved_shoulder_m();
        if shoulder <= 0.0 || !total_m.is_finite() {
            return (total_m.max(1.5), 0.0);
        }
        let max_lanes = lanes * self.max_lane_width_m();
        let band = (total_m - 2.0 * shoulder).min(max_lanes).max(1.5);
        let side = ((total_m - band) * 0.5).max(0.0);
        (band, side)
    }

    /// Widest paved width a road of this class is laid out with, in meters.
    ///
    /// `lanes × 3,50 m` of lanes plus the paved shoulder of the class on both sides, and never
    /// narrower than the class default: a two-lane tertiary is at most 7,00 + 2 × 0,25 = 7,50 m,
    /// a secondary 8,00 m and a primary 8,50 m. It is the ceiling for anything that estimates the
    /// asphalt instead of reading it from the map (the aerial photo reads the gravel shoulder
    /// beside the tarmac as asphalt too), and it is what keeps a rural road from coming out with
    /// the 15 m of an absolute limit.
    ///
    /// `lanes` is the lane count of the road, already widened to two where it carries traffic in
    /// both directions: a class whose default lane count is one is still two lanes wide.
    pub fn max_paved_width_m(self, lanes: u8) -> f32 {
        let lanes = lanes.max(1) as f32;
        let bounded = lanes * self.max_lane_width_m() + 2.0 * self.default_paved_shoulder_m();
        bounded.max(self.default_width_m(lanes as u8))
    }

    /// Narrowest paved width a road of this class is laid out with, in meters.
    ///
    /// `lanes × 2,50 m` plus the shoulder of the class, and never wider than the class default:
    /// 5,50 m on a tertiary, 6,00 m on a secondary, 5,00 m on an unclassified country road. An
    /// estimate below this is a shadow or a tree hiding half of the tarmac, not a narrower road.
    pub fn min_paved_width_m(self, lanes: u8) -> f32 {
        let lanes = lanes.max(1) as f32;
        let bounded = lanes * 2.5 + 2.0 * self.default_paved_shoulder_m();
        bounded.min(self.default_width_m(lanes as u8))
    }

    /// Routing preference weight multiplier (lower is preferred for racing/rally stages).
    pub fn routing_cost_factor(self) -> f64 {
        match self {
            Self::Raceway => 0.75,
            Self::Secondary | Self::Tertiary => 0.90,
            Self::Primary => 0.95,
            Self::Unclassified | Self::Track => 1.0,
            Self::Residential => 1.15,
            Self::Motorway => 1.25,
            Self::Footway => 100.0,
        }
    }
}

/// Physical road surface material tag from OSM `surface`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum RoadSurfaceType {
    Asphalt,
    Dirt,
    Gravel,
    Sand,
    Cobblestone,
}

impl RoadSurfaceType {
    /// A track of earth, gravel or sand: it has no roadside equipment of its own.
    pub fn is_unpaved(&self) -> bool {
        matches!(self, Self::Dirt | Self::Gravel | Self::Sand)
    }

    pub fn to_surface_kind(self) -> SurfaceKind {
        match self {
            Self::Asphalt => SurfaceKind::Road,
            Self::Dirt => SurfaceKind::Dirt,
            Self::Gravel => SurfaceKind::Gravel,
            Self::Sand => SurfaceKind::Sand,
            Self::Cobblestone => SurfaceKind::Pavement,
        }
    }

    /// Tire-surface friction coefficient estimate for AI ideal speed estimation.
    pub fn grip_mu(self) -> f64 {
        match self {
            Self::Asphalt => 1.05,
            Self::Cobblestone => 0.85,
            Self::Gravel => 0.72,
            Self::Dirt => 0.68,
            Self::Sand => 0.55,
        }
    }
}

/// Simulator-agnostic surface classification matching AC's 12 surface slots.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum SurfaceKind {
    Road,
    Pitlane,
    Pavement,
    Kerb,
    Grass,
    Sand,
    Dirt,
    Gravel,
    Water,
    Snow,
    Wall,
    Loose,
}

impl SurfaceKind {
    /// Standard Assetto Corsa collision mesh name prefix (`1ROAD_`, `1GRASS_`, etc.).
    pub fn ac_prefix(self) -> &'static str {
        match self {
            Self::Road => "1ROAD",
            Self::Pitlane => "1PITLANE",
            Self::Pavement => "1PAVEMENT",
            Self::Kerb => "1KERB",
            Self::Grass => "1GRASS",
            Self::Sand => "1SAND",
            Self::Dirt => "1DIRT",
            Self::Gravel => "1GRAVEL",
            Self::Water => "1WATER",
            Self::Snow => "1SNOW",
            Self::Wall => "1WALL",
            Self::Loose => "1LOOSE",
        }
    }
}

/// Diffuse material a generated mesh is drawn with.
///
/// This is the *look* of the surface and is independent of [`SurfaceKind`], which is the AC
/// physics slot (`1ROAD_`, `1GRAVEL_`, ...) and never changes: a gravel track keeps its
/// `1GRAVEL_` name and grip while being drawn with the gravel texture instead of asphalt.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum MeshMaterial {
    /// Main carriageway: dark, coarse asphalt.
    Asphalt,
    /// Quantized asphalt tone (`0..=4`) derived from the aerial orthophoto.
    AsphaltTone(u8),
    /// Local street or secondary road: paler, patched, worn asphalt.
    AsphaltWorn,
    /// Unpaved track: rutted brown dirt.
    Dirt,
    /// Rock cut face of a road cutting (reddish sandstone).
    Rock,
    /// Compacted gravel road.
    Gravel,
    /// Sidewalk paving slabs.
    Pavement,
    /// Granite sett or stone slab of a square or plaza.
    Setts,
    /// Granite/concrete curb face.
    Curb,
    /// Gravel or dirt roadside shoulder / gutter.
    Shoulder,
    /// Tyre-track wear along a wheel path: the polished, slightly darker band the traffic leaves
    /// on the asphalt. Drawn over the carriageway as translucent gear, never as paint.
    Wear,
    /// Decals of the road surface: repair patches, tar-sealed cracks, manhole covers, the broken
    /// edge of the asphalt and the oily centre of a lane. One atlas, one alpha-blended material.
    Decal,
    /// White rendered village facade.
    Facade,
    /// Ochre rendered facade.
    FacadeOchre,
    /// Salmon/pink rendered facade.
    FacadeSalmon,
    /// Terracotta Arabic-tile roof.
    Roof,
    /// Concrete: industrial halls, bridges, modern walls.
    Concrete,
    /// Grass terrain (replaced by the aerial orthophoto when one is available).
    Grass,
    /// Racing kerb: red and white circuit blocks.
    Kerb,
    /// Stone/rendered wall, guardrail, monuments.
    Wall,
    /// Road paint.
    Markings,
    /// Vegetation atlas.
    Tree,
    /// River, stream, canal or lake surface.
    Water,
    /// Coursed Castilian stone masonry (churches, castles, plinths).
    Stone,
    /// Stone masonry facade with village windows.
    FacadeStone,
    /// Smooth rendered plaster (blind party walls and narrow faces).
    Plaster,
    /// Ground-floor village entrance door.
    Door,
    /// Corrugated steel / precast cladding for industrial and farm halls.
    IndustrialWall,
    /// Corrugated metal or fibre-cement industrial roof.
    IndustrialRoof,
    /// Large rolling shutter gate on industrial and farm halls.
    IndustrialDoor,
    /// High industrial clerestory ribbon window.
    Clerestory,
    /// Painted banner of a rally arch. The mesh names the end (`mat_gantry_start` /
    /// `mat_gantry_finish`), so the base material only carries the look of the board.
    Banner,
    /// Galvanised truss leg or lattice bar of a rally arch.
    Truss,
    /// Kilometre post (PK): white plate with black figures on a grey post.
    KilometrePost,
    /// Orange traffic cone with its reflective band.
    Cone,
    /// Straw bale of the fields.
    StrawBale,
    /// Painted plywood board of the start clock.
    ClockBoard,
    /// Canvas of the marshal tent.
    TentCanvas,
    /// Rough stone masonry of the yard walls and the rubble-built houses.
    StoneRubble,
    /// Fired clay brickwork.
    Brick,
    /// The painted atlas of village openings: windows, doors, shutters, quoins and the eave
    /// shadow. Its meshes carry the UVs of one cell, so the material is never tiled.
    FacadeAtlas,
    /// The same atlas cut out: forged iron of a balcony railing.
    FacadeIron,
    /// The shadow band an eave throws on the wall under it.
    EaveShade,
    /// Galvanised steel of the guardrail beam and its posts.
    Galvanised,
    /// White edge post with its black band and its amber reflector.
    DelineatorPost,
}

impl MeshMaterial {
    /// One texture repeat in world meters, so texels keep the same real size on every surface.
    pub fn uv_tile_m(self) -> f32 {
        match self {
            Self::Asphalt | Self::AsphaltWorn | Self::AsphaltTone(_) => 8.0,
            Self::Dirt | Self::Gravel => 4.0,
            Self::Rock => 5.0,
            Self::Concrete | Self::Wall | Self::Roof | Self::Stone | Self::Plaster => 4.0,
            Self::Pavement | Self::Shoulder => 2.0,
            // A plaza is laid in setts, four stones across a 2 m tile, so the joints stay at the
            // size a real hand-cut sett has.
            Self::Setts => 2.0,
            Self::Curb | Self::Door | Self::IndustrialDoor => 1.0,
            Self::Facade | Self::FacadeOchre | Self::FacadeSalmon | Self::FacadeStone => 3.2,
            Self::IndustrialWall | Self::IndustrialRoof | Self::Clerestory => 3.5,
            Self::Grass | Self::Kerb | Self::Markings | Self::Tree => 4.0,
            // Tyre tracks keep the world scale of the asphalt they lie on, so the polish bands
            // stretch along the road instead of repeating as blotches.
            Self::Wear => Self::Asphalt.uv_tile_m(),
            // A decal carries the UV of its atlas cell, which the generator computes from the
            // kind and the distance along the road: there is no single tile size here.
            Self::Decal => 0.0,
            Self::Water => 11.0,
            // A banner is painted on one board: the UVs are the plate itself, never tiled.
            Self::Banner => 0.0,
            Self::Truss | Self::KilometrePost | Self::Cone | Self::ClockBoard | Self::TentCanvas => 1.0,
            Self::StrawBale => 1.2,
            // A galvanised sheet repeats every couple of metres so the spangle keeps the size a
            // real coating has, and an edge post carries one post per tile: the band and the
            // reflector of the texture are placed on the height of the post, never repeated.
            Self::Galvanised => 2.0,
            Self::DelineatorPost => 1.0,
            // Village walls are read at arm's length: a 2.4 m repeat lays the courses of stone and
            // the bricks at the size a mason sets them, instead of the half-metre blocks a 4 m
            // repeat turns the dressed stone into.
            Self::StoneRubble | Self::Brick => 2.4,
            // An atlas cell is one opening: its UVs come from the cell, never from a repeat. The
            // tile is positive only because a few callers divide by it.
            Self::FacadeAtlas | Self::FacadeIron | Self::EaveShade => 1.0,
        }
    }
}

/// Widest `waterway=canal` that is taken as a farm irrigation ditch instead of a water body.
///
/// A mapped acequia is a channel a hoe wide to three metres; a wider canal is an engineered
/// waterway and keeps the excavated bed and its water sheet.
pub const IRRIGATION_CANAL_MAX_WIDTH_M: f64 = 3.0;

/// OSM `waterway=*` classification of a running-water line.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum WaterwayKind {
    River,
    Stream,
    Canal,
    Drain,
    Ditch,
    Other,
}

impl WaterwayKind {
    /// Reads an OSM `waterway` tag value.
    pub fn from_osm(value: &str) -> Self {
        match value {
            "river" => Self::River,
            "stream" | "brook" => Self::Stream,
            "canal" => Self::Canal,
            "drain" => Self::Drain,
            "ditch" => Self::Ditch,
            _ => Self::Other,
        }
    }

    /// Water width in meters when OSM does not tag one.
    pub fn default_width_m(self) -> f64 {
        match self {
            Self::River => 12.0,
            Self::Stream => 2.0,
            Self::Canal => 4.0,
            Self::Drain => 2.5,
            Self::Ditch => 1.5,
            Self::Other => 3.0,
        }
    }

    /// How far the bed sits below the water surface, in meters.
    ///
    /// A big river carries more water than a brook, so the depth grows with its width.
    pub fn depth_m(self, width_m: f64) -> f64 {
        match self {
            Self::River => (0.8 + 0.04 * width_m).clamp(0.8, 2.0),
            Self::Stream => 0.6,
            Self::Canal => 1.0,
            Self::Drain | Self::Ditch | Self::Other => 0.5,
        }
    }

    /// Whether an OSM line of this class is a farm irrigation ditch of the Spanish countryside.
    ///
    /// Those are the raised concrete U channels that carry water to the fields: `waterway=ditch`
    /// always, and `waterway=canal` when it is narrow (up to [`IRRIGATION_CANAL_MAX_WIDTH_M`]) or
    /// carries no width at all, which is what a mapped acequia usually looks like. A wide canal is
    /// an engineered navigable or hydroelectric channel and is drawn as the water body it is.
    ///
    /// A ditch is a handled channel in the field, so the built-up land test is the caller's: in
    /// town the same tag is a gutter along the kerb.
    pub fn is_irrigation_ditch(self, width_m: Option<f64>) -> bool {
        let narrow = width_m.is_none_or(|w| w.is_finite() && w <= IRRIGATION_CANAL_MAX_WIDTH_M);
        match self {
            Self::Ditch => true,
            Self::Canal => narrow,
            _ => false,
        }
    }
}

/// A river, stream or canal to dig into the terrain and cover with water.
#[derive(Debug, Clone, PartialEq)]
pub struct WaterwayInput {
    /// OSM way id, so the water meshes keep a stable name between builds.
    pub id: i64,
    pub kind: WaterwayKind,
    /// Water width in meters from OSM (`width` tag); [`WaterwayKind::default_width_m`] otherwise.
    pub width_m: Option<f64>,
    /// `true` for a channel that carries no water most of the year.
    ///
    /// It is dug as a U section with a gravel bed and no water sheet: the sheet of a dry
    /// channel is what used to draw a flat green ribbon across the plain.
    pub dry: bool,
    /// `true` for a farm irrigation ditch: a raised concrete U of farmland, not a natural bed.
    ///
    /// [`WaterwayKind::is_irrigation_ditch`] decides from the OSM class and the width; the caller
    /// switches it off inside built-up land, where a ditch is a gutter and not this channel.
    pub ditch: bool,
    /// Centerline in local meters, in OSM node order.
    pub points: Vec<Point2>,
}

/// A standing water body (`natural=water`, `landuse=reservoir|basin`, `waterway=riverbank`).
#[derive(Debug, Clone, PartialEq)]
pub struct LakeInput {
    /// OSM element id, so the water meshes keep a stable name between builds.
    pub id: i64,
    /// Closed or open shoreline ring in local meters.
    pub polygon: Vec<Point2>,
}

/// Every water feature of the scene: what the terrain digs and what the water sheet covers.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct WaterInput {
    pub waterways: Vec<WaterwayInput>,
    pub lakes: Vec<LakeInput>,
}

impl WaterInput {
    /// Whether there is nothing to dig or to fill.
    pub fn is_empty(&self) -> bool {
        self.waterways.is_empty() && self.lakes.is_empty()
    }
}

/// What holds a bridge span up, from the tags of its way.
///
/// `bridge=yes` only says there is a crossing: the map names the structure in
/// `bridge:structure`, its material in `material`, or marks the old ones with `historic=bridge`.
/// The span and the class of road finish the rest of the decision, and that is what
/// [`BridgeStructure::Unspecified`] leaves open.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub enum BridgeStructure {
    /// The tags say nothing: the span and the road decide.
    #[default]
    Unspecified,
    /// `bridge:structure=arch`, `material=stone|masonry` or `historic=bridge`.
    MasonryArch,
    /// A structure the tags name as something else, or an engineered viaduct or aqueduct.
    Deck,
}

/// A paved area beside the road: a car park or a pedestrian square.
///
/// It is drawn as one flat-ish slab: its border follows the carriageway where it touches it (so no
/// step against the kerb) and the terrain elsewhere, smoothed between. What it is paved with comes
/// from `surface`.
#[derive(Debug, Clone, PartialEq)]
pub struct PavedAreaInput {
    /// OSM element id, so the mesh keeps a stable name between builds.
    pub id: i64,
    /// Closed ring in local meters.
    pub polygon: Vec<Point2>,
    pub kind: PavedAreaKind,
    pub surface: RoadSurfaceType,
    /// Mapped number of car spaces, when OSM has one.
    pub capacity: Option<u32>,
    pub name: Option<String>,
}

/// What a paved area beside the road is for.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum PavedAreaKind {
    /// A car park (`amenity=parking`): drivable, and occasionally worth bay lines on.
    CarPark,
    /// A pedestrian square or plaza (`place=square`, `highway=pedestrian` with `area=yes`,
    /// `area:highway=pedestrian`).
    Square,
    /// The paved outline of a street or a footway (`area:highway=<road class>`): the tarmac
    /// between the kerbs, drawn as an area instead of as a line down its middle.
    RoadOutline,
}

/// Input road polyline/way passed from `core-geo` (bridged by `pipeline`).
#[derive(Debug, Clone, PartialEq)]
pub struct RoadInput {
    pub id: u64,
    pub name: Option<String>,
    pub kind: HighwayKind,
    pub surface: RoadSurfaceType,
    pub lanes: u8,
    pub width_m: Option<f32>,
    pub oneway: bool,
    pub bridge: bool,
    /// What the tags say holds the `bridge` span up; [`BridgeStructure::Unspecified`] when they
    /// say nothing, or when the way is not a bridge at all.
    pub bridge_structure: BridgeStructure,
    pub tunnel: bool,
    pub layer: i32,
    /// Ordered topological node IDs corresponding 1-to-1 with `points`.
    pub node_ids: Vec<u64>,
    /// Ordered local coordinates `(x, z)` in meters.
    pub points: Vec<Point2>,
}

impl RoadInput {
    /// Effective carriageway width in meters.
    ///
    /// This is the whole paved width of the way, paved shoulders included: it is what the aerial
    /// photo and the `width` tag measure, and what two tracks of the same road compare.
    pub fn effective_width_m(&self) -> f32 {
        self.width_m
            .filter(|w| *w > 0.5)
            .unwrap_or_else(|| self.kind.default_width_m(self.lanes))
    }

    /// `(lane band, paved shoulder of one side)` of this way, in meters.
    ///
    /// See [`HighwayKind::cross_section_m`]: the paved width of [`Self::effective_width_m`] is
    /// split so that the lanes never take more than a standard lane each.
    pub fn cross_section_m(&self) -> (f32, f32) {
        self.kind
            .cross_section_m(self.lanes, self.effective_width_m())
    }
}

/// OSM `sidewalk`, `sidewalk:left` and `sidewalk:right` tagging, interpreted per road side.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SidewalkTag {
    Both,
    Left,
    Right,
    No,
    Separate,
}

impl SidewalkTag {
    /// Whether the left-hand side of the way carries a sidewalk.
    pub fn has_left(self) -> bool {
        matches!(self, Self::Both | Self::Left)
    }

    /// Whether the right-hand side of the way carries a sidewalk.
    pub fn has_right(self) -> bool {
        matches!(self, Self::Both | Self::Right)
    }
}

/// On-street parking along one side of a road, from `parking:lane:*` (the old scheme) and
/// `parking:left|right|both` (the new one).
///
/// A parking lane is not a band of its own: the cars stand on the carriageway, so the strip only
/// makes the carriageway wider on that side. Only `on_kerb` parks over the sidewalk instead.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ParkingLane {
    /// `parallel` / `lane`: cars nose to tail along the kerb.
    Parallel,
    /// `diagonal` or `perpendicular`: cars nose in, so the strip is a car long.
    Angled,
    /// `half_on_kerb`: half the car over the sidewalk, `angled` when they nose in.
    HalfOnKerb { angled: bool },
    /// `on_kerb`: the whole car over the sidewalk.
    OnKerb,
}

impl ParkingLane {
    /// Parses an OSM `parking:lane:<side>` value (the old scheme, where the value is the
    /// orientation) into a parking lane. `None` for `no`, `separate` and anything unknown.
    pub fn from_parking_lane_tag(tag: &str) -> Option<Self> {
        match tag.trim().to_ascii_lowercase().as_str() {
            "parallel" | "parallel,free" | "parallel,marked" => Some(Self::Parallel),
            "diagonal" | "perpendicular" => Some(Self::Angled),
            "half_on_kerb" => Some(Self::HalfOnKerb { angled: false }),
            "on_kerb" => Some(Self::OnKerb),
            "street_side" | "no" | "none" | "separate" => None,
            // `yes`, `lane` and `marked` without an orientation park along the kerb.
            "yes" | "lane" | "marked" | "free" => Some(Self::Parallel),
            _ => None,
        }
    }

    /// Reads a `parking:<side>` value of the new scheme, with `parking:<side>:orientation=*`
    /// (`parallel`, `diagonal` or `perpendicular`) giving the orientation of a `lane`.
    pub fn from_parking_side_tag(tag: &str, orientation: Option<&str>) -> Option<Self> {
        let value = tag.trim().to_ascii_lowercase();
        let angled = orientation.is_some_and(|o| {
            matches!(
                o.trim().to_ascii_lowercase().as_str(),
                "diagonal" | "perpendicular"
            )
        });
        match value.as_str() {
            "lane" | "yes" => Some(if angled { Self::Angled } else { Self::Parallel }),
            "half_on_kerb" => Some(Self::HalfOnKerb { angled }),
            "on_kerb" => Some(Self::OnKerb),
            // A parking area beside the road, a parking lot or nothing at all: the carriageway
            // does not grow for it.
            "street_side" | "no" | "none" | "separate" | "" => None,
            _ => None,
        }
    }

    /// Strip width taken from the carriageway (m): 2.0 m parallel and 4.5 m for cars nosing in,
    /// half that when half the car stands on the sidewalk, and nothing when all of it does.
    pub fn carriageway_width_m(self) -> f64 {
        match self {
            Self::Parallel => 2.0,
            Self::Angled => 4.5,
            Self::HalfOnKerb { angled: false } => 1.0,
            Self::HalfOnKerb { angled: true } => 2.25,
            Self::OnKerb => 0.0,
        }
    }
}

/// Explicit centre-line paint asked for by a road's tags (`marking:centre=*`), overriding the
/// rule that picks it from `overtaking`, curves and junctions.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CentreLine {
    /// No paint on the centre at all.
    None,
    /// Dashed (M-1.1, M-1.2 or M-1.3 by road class).
    Dashed,
    /// One continuous line (M-2.1 or M-2.2 by road class).
    Solid,
    /// Two continuous parallel lines, M-2.3a or M-2.3b by road class.
    Double,
    /// A continuous line beside a dashed one (Norma 8.2-IC M-3.x, "línea continua adosada a
    /// discontinua"): overtaking is allowed only in the direction whose lane adjoins the dashed
    /// line. `solid_left` is `true` when the continuous line is the one on the left of the road's
    /// forward direction (negative lateral offset), i.e. the oncoming direction is the one that
    /// may not overtake.
    OvertakingOneSide { solid_left: bool },
}

/// Paint the aerial orthophoto shows along a way, when the photo is confident enough to add it.
///
/// This is the only path by which the detector can put paint on a road: the map says nothing, the
/// photograph says there is a line, and the road is painted with the pattern the photo shows.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct PhotoPaint {
    /// Centre paint the photo shows (`None` when it only shows edge lines).
    pub centre: Option<CentreLine>,
    /// The photo shows continuous edge lines on both sides of the carriageway.
    pub edges: bool,
}

/// OSM street tags for one road that shape the generated geometry.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct RoadStreetTags {
    /// `overtaking=*`: `false` for `overtaking=no`, `true` for any other value.
    pub overtaking: Option<bool>,
    /// `overtaking:forward=*`: `false` for `no`, `true` for any other value, `None` when untagged.
    pub overtaking_forward: Option<bool>,
    /// `overtaking:backward=*`: `false` for `no`, `true` for any other value, `None` when untagged.
    pub overtaking_backward: Option<bool>,
    /// `marking:centre=*`, when it names a known paint.
    pub centre_line: Option<CentreLine>,
    /// `sidewalk=*`.
    pub sidewalk: Option<SidewalkTag>,
    /// `sidewalk:left=*`.
    pub sidewalk_left: Option<SidewalkTag>,
    /// `sidewalk:right=*`.
    pub sidewalk_right: Option<SidewalkTag>,
    /// `sidewalk:width`.
    pub sidewalk_width_m: Option<f32>,
    /// `sidewalk:left:width`.
    pub sidewalk_left_width_m: Option<f32>,
    /// `sidewalk:right:width`.
    pub sidewalk_right_width_m: Option<f32>,
    /// On-street parking on the left: `parking:lane:left=*` or `parking:left=*`.
    pub parking_left: Option<ParkingLane>,
    /// On-street parking on the right: `parking:lane:right=*` or `parking:right=*`.
    pub parking_right: Option<ParkingLane>,
    /// `parking:left:width` or `parking:lane:left:width`.
    pub parking_left_width_m: Option<f32>,
    /// `parking:right:width` or `parking:lane:right:width`.
    pub parking_right_width_m: Option<f32>,
    /// `lanes:forward`.
    pub lanes_forward: Option<u8>,
    /// `lanes:backward`.
    pub lanes_backward: Option<u8>,
    /// Explicit OSM `lanes`, so an inferred lane count never paints a centre line by itself.
    pub lanes: Option<u8>,
    /// `lane_markings=yes|no`.
    pub lane_markings: Option<bool>,
    /// `maxspeed` of the way in km/h, the speed the overtaking sight distance is measured against
    /// (`Norma 3.1-IC`, tablas 3.2 y 3.3).
    pub maxspeed_kmh: Option<u16>,
    /// `junction=roundabout`.
    pub roundabout: bool,
    /// `highway=service` (driveways, alleys, parking aisles): never gets automatic sidewalks.
    pub is_service: bool,
    /// Paint the aerial photo shows along this way but the tags do not imply: `Some(kind)` when
    /// the photo confidently shows a centre line, and whether it also shows both edge lines.
    ///
    /// The tags stay the authority on what the map says; this is the photo's say on what is
    /// really painted on the ground, which is how a country road that OSM leaves untagged still
    /// gets the line the photograph shows.
    pub photo_paint: Option<PhotoPaint>,
}

impl RoadStreetTags {
    /// Sidewalk presence on one side, `sidewalk:left/right` overriding `sidewalk`. `None` when untagged.
    pub fn has_sidewalk(&self, left: bool) -> Option<bool> {
        let side = if left {
            self.sidewalk_left
        } else {
            self.sidewalk_right
        };
        side.or(self.sidewalk).map(|tag| {
            if left {
                tag.has_left()
            } else {
                tag.has_right()
            }
        })
    }

    /// Sidewalk width on one side from `sidewalk:<side>:width`, falling back to `sidewalk:width`.
    pub fn sidewalk_width_m(&self, left: bool) -> Option<f32> {
        let side = if left {
            self.sidewalk_left_width_m
        } else {
            self.sidewalk_right_width_m
        };
        side.or(self.sidewalk_width_m)
            .filter(|w| *w > 0.2)
    }

    /// On-street parking on one side, or `None` when the side is not tagged for parking.
    pub fn parking_lane(&self, left: bool) -> Option<ParkingLane> {
        if left {
            self.parking_left
        } else {
            self.parking_right
        }
    }

    /// Width the parking strip takes from the carriageway on one side (m): `0.0` when the side
    /// has no parking lane or the cars stand on the sidewalk. A tagged width wins over the width
    /// of the orientation.
    pub fn parking_width_m(&self, left: bool) -> f64 {
        let Some(lane) = self.parking_lane(left) else {
            return 0.0;
        };
        let tagged = if left {
            self.parking_left_width_m
        } else {
            self.parking_right_width_m
        };
        tagged
            .map(f64::from)
            .filter(|w| *w > 0.5)
            .unwrap_or_else(|| lane.carriageway_width_m())
    }
}

/// OSM street-level annotations that refine urban geometry, keyed by OSM way id for road tags.
///
/// Absent entries fall back to tag-free defaults (no sidewalks, no OSM crossings painted and the
/// junction-proximity crossing heuristic stays active).
#[derive(Debug, Clone, Default, PartialEq)]
pub struct StreetAnnotations {
    /// Per-road tags keyed by [`RoadInput::id`].
    pub roads: BTreeMap<u64, RoadStreetTags>,
    /// `highway=crossing` nodes (`crossing=zebra|marked|uncontrolled`) in local meters.
    pub crossings: Vec<Point2>,
    /// `highway=give_way` nodes in local meters.
    pub give_ways: Vec<Point2>,
    /// `highway=stop` nodes in local meters.
    pub stops: Vec<Point2>,
    /// Built-up areas (`landuse=residential` and the rest of the urban land cover) in local meters.
    /// A road only counts as urban inside one of these; the fields around it never do.
    pub urban_areas: Vec<Vec<Point2>>,
    /// Per-edge sidewalk widths `[left, right]` in meters after fitting streets to façades.
    pub edge_sidewalks: BTreeMap<usize, [f64; 2]>,
    /// Per-edge shoulder width in meters after fitting streets to façades.
    pub edge_shoulders: BTreeMap<usize, f64>,
}

impl StreetAnnotations {
    /// Registers the street tags of one road.
    pub fn with_road_tags(mut self, road_id: u64, tags: RoadStreetTags) -> Self {
        self.roads.insert(road_id, tags);
        self
    }

    /// Records the paint the aerial photo shows on one road, leaving its OSM tags as they are.
    ///
    /// The photo never overrides what the map says: `marking:centre=none` still means no paint.
    /// It only fills the silence the tags leave.
    pub fn with_road_photo_paint(mut self, road_id: u64, paint: PhotoPaint) -> Self {
        let tags = self.roads.remove(&road_id).unwrap_or_default();
        self.roads.insert(road_id, RoadStreetTags { photo_paint: Some(paint), ..tags });
        self
    }

    /// Adds one built-up area ring in local meters.
    pub fn with_urban_area(mut self, ring: Vec<Point2>) -> Self {
        self.urban_areas.push(ring);
        self
    }

    /// Adds an OSM zebra-crossing node.
    pub fn with_crossing(mut self, pos: Point2) -> Self {
        self.crossings.push(pos);
        self
    }

    /// Adds an OSM give-way node.
    pub fn with_give_way(mut self, pos: Point2) -> Self {
        self.give_ways.push(pos);
        self
    }

    /// Adds an OSM stop node.
    pub fn with_stop(mut self, pos: Point2) -> Self {
        self.stops.push(pos);
        self
    }

    /// Registers facade-fitted sidewalk widths `[left, right]` in meters for `edge_idx`.
    pub fn with_edge_sidewalks(mut self, edge_idx: usize, widths: [f64; 2]) -> Self {
        self.edge_sidewalks.insert(edge_idx, widths);
        self
    }

    /// Registers facade-fitted shoulder width in meters for `edge_idx`.
    pub fn with_edge_shoulder(mut self, edge_idx: usize, shoulder_m: f64) -> Self {
        self.edge_shoulders.insert(edge_idx, shoulder_m);
        self
    }

    /// Shoulder width in meters for `edge_idx`, using the facade-fitted override when present.
    pub fn shoulder_for_edge(&self, edge_idx: usize, default_shoulder_m: f64) -> f64 {
        self.edge_shoulders
            .get(&edge_idx)
            .copied()
            .unwrap_or(default_shoulder_m)
    }

    /// Street tags of a road, or tag-free defaults when the road carries no annotation.
    pub fn road_tags(&self, road_id: u64) -> RoadStreetTags {
        self.roads.get(&road_id).copied().unwrap_or_default()
    }

    /// Sidewalk widths `[left, right]` in meters for `edge_idx` (`0.0` means no sidewalk).
    pub fn sidewalk_widths_for_edge(
        &self,
        edge_idx: usize,
        way_id: u64,
        kind: HighwayKind,
        urban: bool,
    ) -> [f64; 2] {
        if let Some(&widths) = self.edge_sidewalks.get(&edge_idx) {
            return widths;
        }
        let tags = self.road_tags(way_id);
        let (left, right) = crate::mesh_gen::sidewalk_sides(&tags, kind, urban);
        [
            if left {
                crate::mesh_gen::sidewalk_width_for(&tags, kind, true)
            } else {
                0.0
            },
            if right {
                crate::mesh_gen::sidewalk_width_for(&tags, kind, false)
            } else {
                0.0
            },
        ]
    }

    /// On-street parking strip widths `[left, right]` in meters of the road (`0.0` means that the
    /// side has no parking lane along the carriageway).
    pub fn parking_widths_for_road(&self, way_id: u64) -> [f64; 2] {
        let tags = self.road_tags(way_id);
        [tags.parking_width_m(true), tags.parking_width_m(false)]
    }
}

/// Input building footprint in local meters.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct BuildingInput {
    pub id: u64,
    /// Polygon vertices in local `(x, z)` meters (open or closed ring).
    pub polygon: Vec<Point2>,
    pub height_m: f32,
    pub levels: Option<u32>,
    pub kind: Option<String>,
    pub roof_shape: Option<String>,
    pub building_colour: Option<String>,
    pub roof_colour: Option<String>,
    pub building_material: Option<String>,
    pub amenity_or_shop: Option<String>,
}

/// Input perimeter wall polyline (`barrier=wall`, farmyard, or parcel boundary) in local meters.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct WallInput {
    pub id: u64,
    /// Polyline vertices in local `(x, z)` meters.
    pub points: Vec<Point2>,
    pub closed: bool,
    pub height_m: f32,
    pub material: Option<String>,
    pub from_farmyard: bool,
}

impl BuildingInput {
    /// Effective height in meters (defaults to 3.2m per level, or 6.0m fallback).
    pub fn effective_height_m(&self) -> f32 {
        if self.height_m > 0.5 {
            self.height_m
        } else if let Some(lvl) = self.levels.filter(|&l| l > 0) {
            lvl as f32 * 3.2
        } else {
            6.0
        }
    }
}

/// Abstraction over a 2D terrain DEM sampler.
///
/// Sampling never writes: the same point gives the same height whatever thread asks, and the mesh
/// terrain asks for many points at once, so the sampler is shared between threads.
pub trait TerrainSampler: Sync {
    /// Sample terrain elevation `y` in meters at local coordinate `(x, z)`.
    fn sample_height(&self, x: f64, z: f64) -> f64;

    /// Side of one cell of the relief raster this sampler reads, in metres, when it has one.
    ///
    /// The vertical profile widens its averaging along the road with the cell: a five-metre MDT
    /// tells the road where the ground is every five metres, and a thirty-metre global DEM every
    /// thirty, so the second one may not be copied cell by cell without a bump per cell. `None`
    /// (a synthetic terrain, a flat scene) leaves the profile at its own window.
    fn cell_size_m(&self) -> Option<f64> {
        None
    }
}

impl<F> TerrainSampler for F
where
    F: Fn(f64, f64) -> f64 + Sync,
{
    fn sample_height(&self, x: f64, z: f64) -> f64 {
        self(x, z)
    }
}

/// Simple bilinear regular grid terrain sampler for standalone usage and tests.
#[derive(Debug, Clone)]
pub struct GridTerrain {
    pub origin_x: f64,
    pub origin_z: f64,
    pub cell_size: f64,
    pub cols: usize,
    pub rows: usize,
    pub heights: Vec<f64>,
}

impl GridTerrain {
    pub fn new(
        origin_x: f64,
        origin_z: f64,
        cell_size: f64,
        cols: usize,
        rows: usize,
        heights: Vec<f64>,
    ) -> Result<Self, SolverError> {
        if cols < 2 || rows < 2 || cell_size <= 0.0 || heights.len() != cols * rows {
            return Err(SolverError::InvalidInput(
                "GridTerrain requires cols >= 2, rows >= 2, cell_size > 0, and heights.len() == cols * rows".into(),
            ));
        }
        Ok(Self {
            origin_x,
            origin_z,
            cell_size,
            cols,
            rows,
            heights,
        })
    }

    /// Create a flat terrain at a constant height.
    pub fn flat(height: f64) -> Self {
        Self {
            origin_x: -10_000.0,
            origin_z: -10_000.0,
            cell_size: 10_000.0,
            cols: 3,
            rows: 3,
            heights: vec![height; 9],
        }
    }
}

impl TerrainSampler for GridTerrain {
    fn cell_size_m(&self) -> Option<f64> {
        Some(self.cell_size)
    }

    fn sample_height(&self, x: f64, z: f64) -> f64 {
        let fx = ((x - self.origin_x) / self.cell_size).clamp(0.0, (self.cols - 1) as f64);
        let fz = ((z - self.origin_z) / self.cell_size).clamp(0.0, (self.rows - 1) as f64);
        let ix = (fx.floor() as usize).min(self.cols - 2);
        let iz = (fz.floor() as usize).min(self.rows - 2);
        let tx = fx - ix as f64;
        let tz = fz - iz as f64;

        let h00 = self.heights[iz * self.cols + ix];
        let h10 = self.heights[iz * self.cols + ix + 1];
        let h01 = self.heights[(iz + 1) * self.cols + ix];
        let h11 = self.heights[(iz + 1) * self.cols + ix + 1];

        let hx0 = h00 + (h10 - h00) * tx;
        let hx1 = h01 + (h11 - h01) * tx;
        hx0 + (hx1 - hx0) * tz
    }
}

/// Errors produced by `terracorsa-road-solver`.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum SolverError {
    InvalidInput(String),
    NoPathFound(String),
    NoCycleFound(String),
    SolverDidNotConverge(String),
}

impl fmt::Display for SolverError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::InvalidInput(msg) => write!(f, "Invalid input: {msg}"),
            Self::NoPathFound(msg) => write!(f, "No path found: {msg}"),
            Self::NoCycleFound(msg) => write!(f, "No closed circuit cycle found: {msg}"),
            Self::SolverDidNotConverge(msg) => write!(f, "Elevation solver did not converge: {msg}"),
        }
    }
}

impl std::error::Error for SolverError {}

/// Helper: minimum distance from point `p` to 2D segment `(a, b)`, returning `(distance, t_param, closest_point)`.
pub(crate) fn closest_point_on_segment(p: Point2, a: Point2, b: Point2) -> (f64, f64, Point2) {
    let ab = b - a;
    let len_sq = ab.dot(ab);
    if len_sq <= 1e-12 {
        return (p.dist(a), 0.0, a);
    }
    let t = ((p - a).dot(ab) / len_sq).clamp(0.0, 1.0);
    let proj = a.lerp(b, t);
    (p.dist(proj), t, proj)
}

/// Helper: 2D segment intersection test between `(a1, a2)` and `(b1, b2)`.
/// Returns `Some((t_a, t_b, point))` if segments intersect with `0 <= t_a, t_b <= 1`.
pub(crate) fn segment_crossing_2d(
    a1: Point2,
    a2: Point2,
    b1: Point2,
    b2: Point2,
) -> Option<(f64, f64, Point2)> {
    let r = a2 - a1;
    let s = b2 - b1;
    let denom = r.cross(s);
    if denom.abs() < 1e-9 {
        return None;
    }
    let qmp = b1 - a1;
    let t = qmp.cross(s) / denom;
    let u = qmp.cross(r) / denom;
    const EPS: f64 = 1e-6;
    if (-EPS..=1.0 + EPS).contains(&t) && (-EPS..=1.0 + EPS).contains(&u) {
        let tc = t.clamp(0.0, 1.0);
        let uc = u.clamp(0.0, 1.0);
        Some((tc, uc, a1.lerp(a2, tc)))
    } else {
        None
    }
}

/// Evaluate 2D Centripetal Catmull-Rom spline ($\alpha = 0.5$) between `p1` and `p2`
/// using Barry-Goldman parameterization at `u` in `[0.0, 1.0]`.
pub(crate) fn centripetal_catmull_rom_2d(
    p0: Point2,
    p1: Point2,
    p2: Point2,
    p3: Point2,
    u: f64,
) -> Point2 {
    #[inline]
    fn interp(a: Point2, b: Point2, ta: f64, tb: f64, t: f64) -> Point2 {
        let denom = tb - ta;
        if denom.abs() < 1e-9 {
            return a;
        }
        let w = (t - ta) / denom;
        a.lerp(b, w)
    }

    let d0 = p0.dist(p1).max(1e-4).sqrt();
    let d1 = p1.dist(p2).max(1e-4).sqrt();
    let d2 = p2.dist(p3).max(1e-4).sqrt();
    let t0 = 0.0;
    let t1 = t0 + d0;
    let t2 = t1 + d1;
    let t3 = t2 + d2;
    let t = t1 + u.clamp(0.0, 1.0) * (t2 - t1);

    let a1 = interp(p0, p1, t0, t1, t);
    let a2 = interp(p1, p2, t1, t2, t);
    let a3 = interp(p2, p3, t2, t3, t);
    let b1 = interp(a1, a2, t0, t2, t);
    let b2 = interp(a2, a3, t1, t3, t);
    interp(b1, b2, t1, t2, t)
}

/// Evaluate 3D Centripetal Catmull-Rom spline ($\alpha = 0.5$) between `p1` and `p2`
/// at `u` in `[0.0, 1.0]`.
pub(crate) fn centripetal_catmull_rom_3d(
    p0: Point3,
    p1: Point3,
    p2: Point3,
    p3: Point3,
    u: f64,
) -> Point3 {
    #[inline]
    fn interp3(a: Point3, b: Point3, ta: f64, tb: f64, t: f64) -> Point3 {
        let denom = tb - ta;
        if denom.abs() < 1e-9 {
            return a;
        }
        let w = (t - ta) / denom;
        Point3::new(
            a.x + (b.x - a.x) * w,
            a.y + (b.y - a.y) * w,
            a.z + (b.z - a.z) * w,
        )
    }

    let d0 = p0.dist(p1).max(1e-4).sqrt();
    let d1 = p1.dist(p2).max(1e-4).sqrt();
    let d2 = p2.dist(p3).max(1e-4).sqrt();
    let t0 = 0.0;
    let t1 = t0 + d0;
    let t2 = t1 + d1;
    let t3 = t2 + d2;
    let t = t1 + u.clamp(0.0, 1.0) * (t2 - t1);

    let a1 = interp3(p0, p1, t0, t1, t);
    let a2 = interp3(p1, p2, t1, t2, t);
    let a3 = interp3(p2, p3, t2, t3, t);
    let b1 = interp3(a1, a2, t0, t2, t);
    let b2 = interp3(a2, a3, t1, t3, t);
    interp3(b1, b2, t1, t2, t)
}
