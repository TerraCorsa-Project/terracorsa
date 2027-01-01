// SPDX-License-Identifier: AGPL-3.0-or-later

//! Game-agnostic 3D geometry chunk generator, terrain stitcher, building
//! extruder, AI racing-line spline solver, and automatic TV camera placer.

use std::collections::{BTreeMap, BTreeSet, HashMap, HashSet};
use std::ops::{Add, Sub};
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::Mutex;
use std::time::{Duration, Instant};

use crate::square::Squared;

use rayon::prelude::*;

use crate::ai_loop::AiLoopStep;
use crate::bridge_approach;
use crate::bridge_edge::{DeckEdge, TownEdges};
use crate::cross_section::{
    carriageway_offset, carriageway_slope, peralte_rad, smooth_peralte, VergeConfig, VergeSection,
    DITCH_GRAVEL_CUT_M, DITCH_HALF_M, DITCH_LIP_M, MAX_PERALTE_GRAD_RAD_PER_M,
};
use crate::elevation_solver::{limit_vertical_curvature, ElevationSolution};
use crate::facade::{
    self, FaceRequest, OpeningKind, WallFinish, CELL_EAVE_SHADE, CELL_IRON, CELL_QUOIN,
    CELL_SHUTTER, CORNER_MARGIN_M, EAVE_BAND_M, PLINTH_HEIGHT_M, QUOIN_HEIGHT_M, QUOIN_WIDTH_M,
};
use crate::graph::{
    CenterlineSample, EdgeRef, JunctionGroup, RoadEdge, RoadGraph, SolvedModeKind, SolvedTrack,
    DEFAULT_JUNCTION_CLUSTER_M, MAX_JUNCTION_GROUP_SPAN_M,
};
use crate::mesh_names::is_drivable_mesh_name;
use crate::reach::Reach;
use crate::region_style::{self, RoofCovering, RoofStyle};
use crate::town::{HouseGrid, TownMask, TOWN_HOUSE_REACH_M};
use crate::sight::{forbidden_stations, SightObstacles, SightProfile, SightStation};
use crate::types::{
    centripetal_catmull_rom_3d, closest_point_on_segment, segment_crossing_2d, BridgeStructure,
    BuildingInput, CentreLine, HighwayKind, MeshMaterial, PavedAreaInput, Point2, Point3,
    RoadInput,
    RoadStreetTags, RoadSurfaceType, StreetAnnotations, SurfaceKind, TerrainSampler, WallInput,
    WaterInput,
};
use crate::paved_areas::{PavedAreaPlan, RoadSample, RouteBand};
use crate::surface::decals;
use crate::terrain_grade::{RoadDistanceField, FIELD_CELL_M, GRADE_REACH_M, SPLIT_RATIO};
use crate::water::WaterPlan;

/// Margen alrededor de una baldosa del terreno a partir del cual se afina para dibujar el cauce
/// (m).
const WATER_REFINE_MARGIN_M: f64 = 40.0;

/// Paso mínimo de la rejilla del terreno junto al agua (m): un arroyo de dos metros necesita
/// celdas de ese orden para que el cauce no sea un escalón.
const WATER_MIN_STEP_M: f64 = 2.5;

/// Tope de subdivisiones por baldosa junto al agua, para no disparar la memoria.
const WATER_MAX_SUBDIV: usize = 160;

/// Paso máximo del terreno en una baldosa que lleva un aparcamiento o una plaza (m): su borde es
/// una arista dura y un triángulo de terreno más ancho lo cruzaría y asomaría por encima.
const PAVED_AREA_TERRAIN_STEP_M: f64 = 2.0;

/// Margen con el que una baldosa de terreno cuenta como «lleva una plaza» (m).
const PAVED_AREA_TERRAIN_SLACK_M: f64 = 6.0;

/// Ground the surface core keeps around the full-quality band of an open world (m), past the
/// band's own edge.
///
/// The core owns every cell that touches the band, so a way clipped where the band ends already
/// finishes inside ground the core builds. This margin is the rest of what the core sews beside
/// such a way — its asphalt, its verge, its ditch, the foot of its slope — so the ground always
/// reaches past where the asphalt stops and the change of surface never falls on a cell line.
const OPEN_WORLD_CORE_MARGIN_M: f64 = 60.0;

/// Cuartos por eje en los que se parte la baldosa de terreno que lleva la carretera cerca: su
/// foto se pide por trozos de esta cuarta parte, para que una textura de 2048 px dé menos de
/// 0,15 m por téxel sin pagar cuatro veces la memoria de una de 4096 px.
///
/// El nombre de cada trozo lleva su casilla (`1GRASS_tile_3_4_s1_0`) y el `.kn5` le da su propio
/// material y su propia foto. La mitad de la baldosa tiene que caer sobre una línea de vértices
/// de la rejilla (ver `nx_sub` más abajo), o un triángulo cruzaría el corte.
pub const TERRAIN_PHOTO_SLOTS_PER_AXIS: usize = 2;

/// Distancia a la carretera a la que una baldosa de terreno se parte en trozos para la foto (m):
/// más allá, la baldosa entera ya se pide a media resolución y no hay nada que ganar.
///
/// La usa también el núcleo de superficies, que rehace el suelo del pasillo y tiene que cortarlo
/// igual (`surface::output`).
pub const TERRAIN_PHOTO_SPLIT_RADIUS_M: f64 = 100.0;

/// Anchura a partir de la cual una calzada lleva líneas pintadas sin que OSM lo pida. Por debajo
/// es una carretera rural estrecha: sin línea central ni de borde salvo etiqueta explícita.
const WIDE_ROAD_M: f32 = 6.5;

/// Share of a material's tile a plot wall is drawn at.
///
/// A dressed stone of a yard wall is a foot across, not a metre: the stone texture is painted for a
/// wall seen from the street, so the wall of a plot takes half the tile the material asks for and
/// the blocks come out at the size a mason lays them.
const WALL_STONE_TILE_SCALE: f32 = 0.5;

/// Altura del bordillo de la acera sobre el asfalto, en metros.
const SIDEWALK_CURB_H: f64 = 0.14;

/// Canto del tablero de un puente bajo el plano del asfalto, en metros.
const BRIDGE_DECK_DEPTH_M: f64 = 0.85;

/// Luz a partir de la cual un puente sin etiquetas deja de ser el cruce corto de un camino de
/// monte y pasa a ser una obra de fábrica moderna. Un puente de sillería de un solo arco rara vez
/// pasa de veinte metros de luz, y los de dos o tres arcos se quedan en cuarenta.
const MASONRY_ARCH_MAX_SPAN_M: f64 = 40.0;

/// Luz que cubre un arco de sillería: el número de arcos de un puente sale de dividir el vano
/// entre esta medida, redondeando.
const MASONRY_ARCH_SPAN_PER_ARCH_M: f64 = 13.5;

/// Alto del pretil de piedra sobre el tablero, en metros. Es el pretil de una obra vieja: macizo,
/// más alto que el de hormigón de una carretera moderna.
const MASONRY_PARAPET_HEIGHT_M: f64 = 0.95;

/// Canto del pretil de piedra, en metros. Los pretiles de sillería son muros, no barandillas.
const MASONRY_PARAPET_THICKNESS_M: f64 = 0.40;

/// Qué clase de puente se dibuja sobre un vano: la losa de hormigón de siempre, con sus pilas, o
/// la fábrica de sillería con sus arcos.
///
/// La etiqueta manda cuando la hay. Sin etiquetas, el puente es de sillería si es corto y cruza un
/// camino rural fuera de un casco urbano: eso es lo que son los puentes viejos de las carreteras
/// de montaña, y es justo el caso en que la losa de hormigón desentona.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum BridgeKind {
    /// Losa de hormigón sobre pilas: lo moderno, y el defecto de todo lo que no sea de fábrica.
    Deck,
    /// Muros de sillería con arcos de medio punto y pretil de piedra.
    MasonryArch,
}

impl BridgeKind {
    /// Clase de puente de un vano, a partir de lo que dicen las etiquetas del camino.
    ///
    /// `span_m` es la longitud del vano sobre el cauce, no la del camino que lo cruza: un puente
    /// de veinte metros de luz no deja de ser de sillería porque el camino que lo usa mida dos
    /// kilómetros. `kind` es la clase del camino, que separa un camino rural de una carretera
    /// principal, y `urban` marca si el vano cae dentro de un casco urbano.
    fn classify(structure: BridgeStructure, span_m: f64, kind: HighwayKind, urban: bool) -> Self {
        match structure {
            BridgeStructure::MasonryArch => Self::MasonryArch,
            BridgeStructure::Deck => Self::Deck,
            // Sin etiquetas decide el vano y el camino. Una travesía de pueblo no lleva arcos de
            // sillería: allí el cauce se cruza con una losa, o el puente ya viene etiquetado.
            BridgeStructure::Unspecified
                if span_m <= MASONRY_ARCH_MAX_SPAN_M && !urban && is_minor_rural_road(kind) =>
            {
                Self::MasonryArch
            }
            BridgeStructure::Unspecified => Self::Deck,
        }
    }

    /// Arcos que caben en un vano de `span_m` metros, al menos uno.
    fn arch_count(span_m: f64) -> usize {
        ((span_m / MASONRY_ARCH_SPAN_PER_ARCH_M).round() as usize).max(1)
    }
}

/// Si la clase de camino es la de una carretera rural menor, la que cruza los puentes viejos de
/// sillería. Una principal, una secundaria o una autovía cruzan con obra moderna.
fn is_minor_rural_road(kind: HighwayKind) -> bool {
    matches!(
        kind,
        HighwayKind::Tertiary | HighwayKind::Unclassified | HighwayKind::Track
    )
}


/// Lo que cuelga la losa de una acera en un tablero: el canto del puente más el bordillo.
const SIDEWALK_DECK_DEPTH: f64 = BRIDGE_DECK_DEPTH_M + SIDEWALK_CURB_H;

/// Suelo que tiene que seguir más allá del último punto del recorrido: sin él, en AC el coche se
/// sale de la malla y cae al vacío. 200 m son unos 6 s a 120 km/h, tiempo de sobra para levantar
/// el pie y girar; con los 60 m de antes, en una pista de rally el terreno se acababa antes de
/// cruzar el arco de meta.
const MIN_TERRAIN_MARGIN_M: f64 = 200.0;

/// Single 3D mesh vertex (`+X` East, `+Y` Up, `+Z` North/South).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Vertex {
    pub pos: [f32; 3],
    pub normal: [f32; 3],
    pub uv: [f32; 2],
}

/// Simulator-agnostic triangle mesh with surface & physics flags.
#[derive(Debug, Clone, PartialEq)]
pub struct MeshData {
    pub name: String,
    pub material: String,
    pub surface_kind: SurfaceKind,
    pub mesh_material: MeshMaterial,
    pub is_physics: bool,
    pub vertices: Vec<Vertex>,
    pub indices: Vec<u32>,
}

impl MeshData {
    /// Material tag used on invisible physics-only collider meshes (`Kn5Mesh::collision`).
    pub const COLLISION_MATERIAL: &'static str = "collision";

    pub fn new(
        name: impl Into<String>,
        material: impl Into<String>,
        surface_kind: SurfaceKind,
        mesh_material: MeshMaterial,
        is_physics: bool,
    ) -> Self {
        Self {
            name: name.into(),
            material: material.into(),
            surface_kind,
            mesh_material,
            is_physics,
            vertices: Vec::new(),
            indices: Vec::new(),
        }
    }

    /// Returns `true` when this mesh is an invisible physics-only collider.
    pub fn is_collision_only(&self) -> bool {
        self.is_physics && self.material == Self::COLLISION_MATERIAL
    }

    fn is_empty(&self) -> bool {
        self.indices.is_empty()
    }

    /// Parses an optional `#RRGGBB` tint suffix encoded on [`MeshData::material`].
    pub fn tint_rgb(&self) -> Option<[u8; 3]> {
        let (_, hex) = self.material.rsplit_once('#')?;
        if hex.len() != 6 || !hex.bytes().all(|b| b.is_ascii_hexdigit()) {
            return None;
        }
        let r = u8::from_str_radix(&hex[0..2], 16).ok()?;
        let g = u8::from_str_radix(&hex[2..4], 16).ok()?;
        let b = u8::from_str_radix(&hex[4..6], 16).ok()?;
        Some([r, g, b])
    }

    pub(crate) fn push_quad(&mut self, v0: Vertex, v1: Vertex, v2: Vertex, v3: Vertex) {
        // El orden de los vértices sigue a las normales guardadas: el juego descarta las caras
        // traseras, así que un cuadrilátero que gira al revés que sus normales no se ve (los
        // tejados salían negros y las fachadas, invisibles desde la calle).
        let normal = add_normals(add_normals(v0.normal, v1.normal), add_normals(v2.normal, v3.normal));
        let (v1, v2, v3) = if faces_towards_normal(v0.pos, v1.pos, v2.pos, normal) {
            (v1, v2, v3)
        } else {
            (v3, v2, v1)
        };
        let base = self.vertices.len() as u32;
        self.vertices.extend_from_slice(&[v0, v1, v2, v3]);
        self.indices.extend_from_slice(&[base, base + 1, base + 2, base, base + 2, base + 3]);
    }

    pub(crate) fn push_tri(&mut self, v0: Vertex, v1: Vertex, v2: Vertex) {
        let normal = add_normals(add_normals(v0.normal, v1.normal), v2.normal);
        let (v1, v2) = if faces_towards_normal(v0.pos, v1.pos, v2.pos, normal) {
            (v1, v2)
        } else {
            (v2, v1)
        };
        let base = self.vertices.len() as u32;
        self.vertices.extend_from_slice(&[v0, v1, v2]);
        self.indices.extend_from_slice(&[base, base + 1, base + 2]);
    }
}

fn add_normals(a: [f32; 3], b: [f32; 3]) -> [f32; 3] {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}

/// Whether the triangle `(p0, p1, p2)` turns counter-clockwise seen from the side `normal` points
/// to, i.e. whether its geometric normal `(p1 - p0) × (p2 - p0)` agrees with `normal`.
///
/// A zero-area triangle draws nothing either way and counts as agreeing.
fn faces_towards_normal(p0: [f32; 3], p1: [f32; 3], p2: [f32; 3], normal: [f32; 3]) -> bool {
    let u = [p1[0] - p0[0], p1[1] - p0[1], p1[2] - p0[2]];
    let v = [p2[0] - p0[0], p2[1] - p0[1], p2[2] - p0[2]];
    let nx = u[1] * v[2] - u[2] * v[1];
    let ny = u[2] * v[0] - u[0] * v[2];
    let nz = u[0] * v[1] - u[1] * v[0];
    nx * normal[0] + ny * normal[1] + nz * normal[2] >= 0.0
}

/// Spatial tile chunk containing visual and physics meshes.
#[derive(Debug, Clone, PartialEq)]
pub struct GeneratedChunk {
    pub cell_x: i32,
    pub cell_z: i32,
    pub origin: [f32; 3],
    pub meshes: Vec<MeshData>,
}

/// AI spline point compatible with Assetto Corsa `.ai` and rally pace-note splines.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct AiLanePoint {
    pub pos: [f32; 3],
    pub normal: [f32; 3],
    pub dir: [f32; 3],
    pub width_left: f32,
    pub width_right: f32,
    pub distance: f32,
    /// Ideal cornering/braking speed in `m/s`.
    pub ideal_speed: f32,
}

/// Trackside TV camera definition (`in_point` and `out_point` normalized `0.0..1.0`).
#[derive(Debug, Clone, PartialEq)]
pub struct TvCamera {
    pub name: String,
    pub position: [f32; 3],
    pub forward: [f32; 3],
    pub up: [f32; 3],
    pub in_point: f32,
    pub out_point: f32,
}

/// Complete output of the 3D mesh, AI spline, and TV camera generator.
#[derive(Debug, Clone, PartialEq)]
pub struct GeneratedScene {
    pub chunks: Vec<GeneratedChunk>,
    pub ai_fast_lane: Vec<AiLanePoint>,
    pub tv_cameras: Vec<TvCamera>,
    /// El agua de la escena ya cubicada: la etapa de paisaje la necesita para excavar sus losetas
    /// y tender las láminas fuera del pasillo.
    pub water: Option<WaterPlan>,
}

/// Bionda (double-wave steel guardrail) of the Spanish `Norma 3.1-IC`: a 312 mm tall beam whose
/// bottom edge clears the shoulder by 0.60 m, so the beam straddles the 0.75 m a barrier stands
/// at, bolted to sigma posts every 4 m.
pub const BIONDA_BEAM_BOTTOM_M: f64 = 0.60;
/// Height of the double-wave beam (m).
pub const BIONDA_BEAM_HEIGHT_M: f64 = 0.312;
/// How far the crests of the wave stand ahead of the post line (m).
pub const BIONDA_BEAM_DEPTH_M: f64 = 0.083;
/// Post spacing (m).
pub const BIONDA_POST_SPACING_M: f64 = 4.0;
/// Length of a terminal (m): the beam ramps down onto the shoulder over this many meters.
pub const BIONDA_RAMP_M: f64 = 8.0;
/// Distance from the asphalt edge to the post line (m). The shoulder is 0.85 m wide, so the
/// bionda stands past it and never reaches into the carriageway.
pub const BIONDA_EDGE_OFFSET_M: f64 = 0.95;
/// Radius below which the outer side of a conventional road gets a bionda (m).
pub const BIONDA_CURVE_RADIUS_M: f64 = 150.0;
/// Distance outside the asphalt edge where the drop of the ground is probed (m).
pub const BIONDA_DROP_PROBE_M: f64 = 4.0;
/// Band outside the asphalt edge over which the drop is measured (m): the worst point of the three
/// decides, so an embankment that only opens up beyond the shoulder still gets its barrier.
pub const BIONDA_DROP_PROBE_BAND_M: [f64; 3] = [3.0, 6.0, 9.0];
/// Side slope (rise over run) steeper than which the verge needs a bionda: 1:3.
pub const BIONDA_SIDE_SLOPE: f64 = 1.0 / 3.0;
/// Clearance kept between a bionda terminal and a junction mouth (m).
pub const BIONDA_JUNCTION_CLEAR_M: f64 = 22.0;
/// Gap between two bionda runs that is closed instead of leaving a hole (m). OC 35/2014 §6.1.4
/// asks for the systems closer than 50 m to be joined continuously.
pub const BIONDA_RUN_JOIN_GAP_M: f64 = 50.0;
/// Shortest bionda run worth a beam (m): under this it is a stub beside a post, not a barrier, and
/// the posts of its stretch keep standing as edge posts.
pub const BIONDA_MIN_RUN_M: f64 = 16.0;
/// Most of a run that each of its ramps takes: the rest stands at full height, or a short run
/// reads as an arch.
const BIONDA_RAMP_SHARE: f64 = 0.25;
/// Rise of the ground beside the road from which that side is a bank and carries no bionda (m).
///
/// Nothing falls into a hillside: a beam there only walls the mountain off the road, so the uphill
/// side is left to the slope. A guardrail mapped on it is a barrier of its own, not this one.
pub const BIONDA_UPHILL_RISE_M: f64 = 0.50;

/// Drop of the ground beside the road from which the barrier stops being optional (m).
///
/// OC 35/2014 §2.1: a `terraplén` higher than 3 m is a risk element whatever its slope; below
/// that it only is when the slope is flatter than 5:1 unfaced or 3:1 faced. The generator probes
/// the ground [`BIONDA_DROP_PROBE_M`] metres outside the asphalt edge, which is where the embankment
/// starts, so this is the height of the slope the driver would roll down.
pub const GUARDRAIL_DROP_THRESHOLD_M: f64 = 3.0;

/// Height of the stone parapet above the shoulder (m).
pub const PARAPET_HEIGHT_M: f64 = 0.70;
/// Thickness of the wall, measured outwards from the post line (m).
pub const PARAPET_THICKNESS_M: f64 = 0.45;
/// Height of the coping of the wall (m) and how far it flies over each face (m).
pub const PARAPET_COPING_HEIGHT_M: f64 = 0.12;
pub const PARAPET_COPING_INSET_M: f64 = 0.06;
/// How far the collider of a parapet reaches below the shoulder (m).
pub const PARAPET_COLLIDER_BURY_M: f64 = 1.00;
/// How far the foot of the parapet reaches below the shoulder (m): the wall is bedded into the
/// verge, so a slope never leaves it hanging in the air.
pub const PARAPET_FOOT_M: f64 = 0.60;
/// Length over which the ends of a parapet run sink into the ground (m). A stone wall has no
/// ramped terminal: it just ends below the surface.
pub const PARAPET_RAMP_M: f64 = 2.5;
/// Shortest parapet run that is worth a wall (m): under this it is a lump of stone, not a barrier.
pub const PARAPET_MIN_RUN_M: f64 = 4.0;
/// Clearance kept between a parapet terminal and the mouth of a junction (m).
///
/// A bionda needs the 22 m of [`BIONDA_JUNCTION_CLEAR_M`] because its beam ramps down onto the
/// shoulder; a parapet ends in half a metre of stone, so it only has to leave the way in clear.
pub const PARAPET_JUNCTION_CLEAR_M: f64 = 8.0;

/// Height of the white edge post above the edge of the carriageway (m), OC 309/90 §4.1.
pub const DELINEATOR_HEIGHT_M: f64 = 1.05;
/// Shortest run of barrier that replaces the edge posts of its stretch (m).
///
/// The post is bolted to the beam where a barrier runs (OC 309/90 §4.3), so a run takes the posts
/// of its whole length out. A stub shorter than this does not: it is shorter than the two spacings
/// the driver reads as a wall beside him, and a stretch of them would leave the edge without beam
/// and without post.
pub const DELINEATOR_BARRIER_MIN_RUN_M: f64 = 25.0;
/// Section of the type-I edge post: 12 cm wide, 8 cm deep (the "A" profile seen from the road).
pub const DELINEATOR_WIDTH_M: f64 = 0.12;
pub const DELINEATOR_DEPTH_M: f64 = 0.08;

/// Station step of the walk that decides where the route runs inside a town (m).
///
/// One metre, the step the audit walks the AI line at: the two have to agree on the station and not
/// only on the rule (see [`crate::town`]).
const TOWN_STATION_M: f64 = 1.0;

/// Spacing of the white edge posts of one side (m) for a bend of `radius_m`.
///
/// OC 309/90 §5 makes the edge post the hectometre counter: one post always stands on a hectometre
/// change and 1 to 9 posts go between them, so the spacing is `100 / (n + 1)`. On a tangent
/// (`R > 700`) that is 50 m, which is the spacing that gives a rural road its look; the tighter the
/// bend, the closer the posts, down to 10 m at `R < 100 m`. `radius_m` non-finite means a straight.
pub fn delineator_spacing_m(radius_m: f64) -> f64 {
    if !radius_m.is_finite() || radius_m > 700.0 {
        50.0
    } else if radius_m > 500.0 {
        100.0 / 3.0
    } else if radius_m > 300.0 {
        25.0
    } else if radius_m > 200.0 {
        20.0
    } else if radius_m > 150.0 {
        100.0 / 6.0
    } else if radius_m >= 100.0 {
        12.5
    } else {
        10.0
    }
}

/// What the corridor laid beside the road to protect it: the biondas, the parapets of the tracks
/// and their meters.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct BarrierReport {
    /// Meters of bionda beam, both sides of every corridor summed.
    pub guardrail_m: f64,
    /// Number of separate runs: each one has two ramped terminals.
    pub guardrail_runs: usize,
    /// Meters of stone parapet, both sides of every track summed.
    pub parapet_m: f64,
    /// Number of separate parapet runs.
    pub parapet_runs: usize,
    /// Wall clock spent laying the beam and the posts, every worker thread summed. The biondas go
    /// in during the mesh pass, so this time is also inside the mesh stage; it is reported apart
    /// to know what the barrier itself costs.
    pub guardrail_time: Duration,
}

/// Totals of a whole generation, added up from every corridor of every worker thread.
#[derive(Debug, Default)]
struct BarrierTotals {
    millimeters: AtomicU64,
    runs: AtomicU64,
    parapet_millimeters: AtomicU64,
    parapet_runs: AtomicU64,
    nanos: AtomicU64,
}

/// What the corridor did with the white edge posts: how many stand, and why the rest did not.
///
/// Every post the generator skips is a hole the audit is going to report, so the reason is worth
/// carrying out of the mesh pass: a barrier or a street replaces the post, a junction mouth or
/// another road's asphalt is a hole nobody can fill.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct DelineatorReport {
    pub placed: usize,
    pub skipped_for_barrier: usize,
    pub skipped_in_town: usize,
    pub skipped_at_junction: usize,
    pub skipped_on_other_road: usize,
}

/// Totals of a whole generation, added up from every corridor of every worker thread.
#[derive(Debug, Default)]
struct DelineatorTotals {
    placed: AtomicU64,
    barrier: AtomicU64,
    town: AtomicU64,
    junction: AtomicU64,
    other_road: AtomicU64,
}

impl DelineatorTotals {
    fn add(&self, report: DelineatorReport) {
        let add = |cell: &AtomicU64, value: usize| {
            cell.fetch_add(value as u64, Ordering::Relaxed);
        };
        add(&self.placed, report.placed);
        add(&self.barrier, report.skipped_for_barrier);
        add(&self.town, report.skipped_in_town);
        add(&self.junction, report.skipped_at_junction);
        add(&self.other_road, report.skipped_on_other_road);
    }

    fn reset(&self) {
        for cell in [
            &self.placed,
            &self.barrier,
            &self.town,
            &self.junction,
            &self.other_road,
        ] {
            cell.store(0, Ordering::Relaxed);
        }
    }

    fn report(&self) -> DelineatorReport {
        let get = |cell: &AtomicU64| cell.load(Ordering::Relaxed) as usize;
        DelineatorReport {
            placed: get(&self.placed),
            skipped_for_barrier: get(&self.barrier),
            skipped_in_town: get(&self.town),
            skipped_at_junction: get(&self.junction),
            skipped_on_other_road: get(&self.other_road),
        }
    }
}

impl BarrierTotals {
    fn add(&self, laid: BarrierReport) {
        if laid.guardrail_m > 0.0 {
            self.millimeters
                .fetch_add((laid.guardrail_m * 1000.0).round() as u64, Ordering::Relaxed);
        }
        if laid.guardrail_runs > 0 {
            self.runs
                .fetch_add(laid.guardrail_runs as u64, Ordering::Relaxed);
        }
        if laid.parapet_m > 0.0 {
            self.parapet_millimeters
                .fetch_add((laid.parapet_m * 1000.0).round() as u64, Ordering::Relaxed);
        }
        if laid.parapet_runs > 0 {
            self.parapet_runs
                .fetch_add(laid.parapet_runs as u64, Ordering::Relaxed);
        }
        if !laid.guardrail_time.is_zero() {
            self.nanos.fetch_add(
                u64::try_from(laid.guardrail_time.as_nanos()).unwrap_or(u64::MAX),
                Ordering::Relaxed,
            );
        }
    }

    fn reset(&self) {
        self.millimeters.store(0, Ordering::Relaxed);
        self.runs.store(0, Ordering::Relaxed);
        self.parapet_millimeters.store(0, Ordering::Relaxed);
        self.parapet_runs.store(0, Ordering::Relaxed);
        self.nanos.store(0, Ordering::Relaxed);
    }

    fn report(&self) -> BarrierReport {
        BarrierReport {
            guardrail_m: self.millimeters.load(Ordering::Relaxed) as f64 / 1000.0,
            guardrail_runs: self.runs.load(Ordering::Relaxed) as usize,
            parapet_m: self.parapet_millimeters.load(Ordering::Relaxed) as f64 / 1000.0,
            parapet_runs: self.parapet_runs.load(Ordering::Relaxed) as usize,
            guardrail_time: Duration::from_nanos(self.nanos.load(Ordering::Relaxed)),
        }
    }
}

/// Configuration for [`MeshGenerator`].
#[derive(Debug, Clone, PartialEq)]
pub struct MeshGenConfig {
    /// Spatial chunk / terrain tile size in meters.
    pub cell_size_m: f64,
    /// Terrain grid vertex spacing in meters.
    pub terrain_step_m: f64,
    /// Extra terrain margin around road bounding box in meters.
    pub terrain_padding_m: f64,
    /// Perfil del borde de la carretera: peralte, bombeo, cuneta, taludes y muros.
    pub verge: VergeConfig,
    /// Curvature threshold (`rad/m`) above which road center markings switch from dashed to solid.
    pub blind_curve_curvature: f64,
    /// Drop of the ground outside the asphalt edge from which a bionda goes in (m). The default is
    /// [`GUARDRAIL_DROP_THRESHOLD_M`], the 3 m `terraplén` of the OC 35/2014: below that height a
    /// barrier is not required unless the slope is very steep.
    pub guardrail_drop_threshold_m: f64,
    /// Whether a track (`highway=track`) with a fall beside it gets a stone parapet. Off by
    /// default: a dirt track has no guard rail, parapet or post unless the map draws one.
    pub track_parapets: bool,
    /// Elevation delta threshold (`|road_y - terrain_y|`) for retaining walls.
    pub wall_height_threshold_m: f64,
    /// Target spacing between consecutive TV cameras in meters.
    pub camera_interval_m: f64,
    /// Optional explicit `[min_x, min_z, max_x, max_z]` bounds for normalized `[0..1, 0..1]` terrain UVs.
    pub terrain_uv_bounds: Option<[f64; 4]>,
}

impl Default for MeshGenConfig {
    fn default() -> Self {
        Self {
            cell_size_m: 200.0,
            terrain_step_m: 10.0,
            terrain_padding_m: 60.0,
            verge: VergeConfig::default(),
            blind_curve_curvature: 0.015,
            guardrail_drop_threshold_m: GUARDRAIL_DROP_THRESHOLD_M,
            track_parapets: false,
            wall_height_threshold_m: 1.2,
            camera_interval_m: 300.0,
            terrain_uv_bounds: None,
        }
    }
}

/// BTreeMap value while splitting a grass mesh: the piece being built and its vertex lookup.
type GrassTilePiece = (MeshData, std::collections::HashMap<[u32; 6], u32>);

/// 3D mesh, terrain, building, AI spline, and camera generator.
pub struct MeshGenerator {
    pub config: MeshGenConfig,
    /// OSM street annotations (sidewalks, crossings, give-way nodes) keyed by OSM way id.
    pub street: StreetAnnotations,
    /// Rivers, streams, canals and lakes to dig into the terrain and cover with water.
    pub water: WaterInput,
    /// Perimeter walls (`barrier=wall`, farmyards, agricultural parcels).
    pub walls: Vec<WallInput>,
    /// Fortification walls (`barrier=city_wall`, `historic=city_walls`): thick stone curtains
    /// with a crenellated parapet, drawn apart from the plot walls.
    pub castle_walls: Vec<WallInput>,
    /// Businesses of the map by building id: awning, shop window and name board.
    shops: BTreeMap<u64, crate::shopfront::ShopSign>,
    /// Car parks and squares (`amenity=parking`, `place=square`) to pave beside the road.
    pub paved_areas: Vec<PavedAreaInput>,
    /// Stretches where the aerial photo shows no centre line, as route-distance ranges in meters,
    /// so none is painted there even though OSM implies one.
    pub centre_line_absent: Vec<(f64, f64)>,
    /// Stretches where the aerial photo shows the centre paint worn, as route-distance ranges in
    /// meters and a wear level in `0.0` (crisp) .. `1.0` (almost gone). Wear fades the paint,
    /// breaks dashes and drops segments, and varies along the road instead of being uniform.
    pub centre_line_worn: Vec<(f64, f64, f32)>,
    /// Biondas laid by the last `generate` call, so the journal can say how many meters went in.
    barriers: BarrierTotals,
    delineators: DelineatorTotals,
    /// Car parks and squares solved by the last `generate` call. The pipeline keeps it to hold
    /// the ground down again where the surface core rebuilds it.
    paved_area_plan: Mutex<Option<PavedAreaPlan>>,
    /// The polygon of an open world, in local metres: what it builds at full quality. Empty for
    /// a stage and for an open world that asked for no polygon.
    open_world: Vec<Point2>,
    /// The closed walk the AI line of an open world follows ([`crate::ai_loop`]), in the order it
    /// drives it. Empty for a stage, a circuit, and an open world that was left with the way the
    /// car spawns on.
    ai_loop: Vec<AiLoopStep>,
    /// Roofs and walls of the place the scene stands in ([`crate::region_style`]).
    region: &'static RoofStyle,
}

/// The bands a build draws: the route of a stage or a street circuit, the polygon of an open
/// world, or nothing at all when the mode carries no requested area.
pub fn reach_of(solved: &SolvedTrack, open_world: &[Point2]) -> Reach {
    match solved.mode {
        SolvedModeKind::FreeRoam => {
            if open_world.len() >= 3 {
                Reach::polygon(open_world)
            } else {
                Reach::everything()
            }
        }
        _ => Reach::route(&solved.centerline.iter().map(|s| s.pos).collect::<Vec<_>>()),
    }
}

impl Default for MeshGenerator {
    fn default() -> Self {
        Self::new(MeshGenConfig::default())
    }
}

const BUILDING_COLLISION_SECTOR_M: f64 = 650.0;
const BUILDING_COLLISION_MAX_VERTS: usize = 56_000;

/// Groups invisible `1WALL_bldg_col_*` perimeter wall prisms by 650 m sector so AC physics
/// stays within a few dozen meshes while never turning roofs into colliders.
#[derive(Default)]
struct BuildingCollisionBatcher {
    sectors: BTreeMap<(i32, i32), Vec<(Point2, MeshData)>>,
}

impl BuildingCollisionBatcher {
    fn push_building(&mut self, prep: &PreparedBuilding) {
        let n = prep.poly.len();
        if n < 3 {
            return;
        }
        let sx = (prep.centroid.x / BUILDING_COLLISION_SECTOR_M).floor() as i32;
        let sz = (prep.centroid.z / BUILDING_COLLISION_SECTOR_M).floor() as i32;
        let batches = self.sectors.entry((sx, sz)).or_default();
        let needed_verts = n * 4;
        let needs_new = batches
            .last()
            .is_none_or(|(_, m)| m.vertices.len() + needed_verts > BUILDING_COLLISION_MAX_VERTS);
        if needs_new {
            let batch_idx = batches.len();
            let name = if batch_idx == 0 {
                format!("1WALL_bldg_col_{sx}_{sz}")
            } else {
                format!("1WALL_bldg_col_{sx}_{sz}_{batch_idx}")
            };
            batches.push((
                prep.centroid,
                MeshData::new(
                    name,
                    MeshData::COLLISION_MATERIAL,
                    SurfaceKind::Wall,
                    MeshMaterial::Wall,
                    true,
                ),
            ));
        }
        let (_, mesh) = batches.last_mut().expect("sector collision batch");
        let base_y = prep.base_y.min(prep.ground_y - 0.5) as f32;
        let top_y = prep.roof_y as f32;
        if top_y <= base_y + 0.05 {
            return;
        }
        for i in 0..n {
            let a = prep.poly[i];
            let c = prep.poly[(i + 1) % n];
            let edge = c.sub(a);
            let len = edge.norm();
            if len < 1e-4 {
                continue;
            }
            let out_n = Point2::new(edge.z / len, -edge.x / len);
            let n3 = [out_n.x as f32, 0.0, out_n.z as f32];
            mesh.push_quad(
                Vertex { pos: [a.x as f32, base_y, a.z as f32], normal: n3, uv: [0.0, 0.0] },
                Vertex { pos: [c.x as f32, base_y, c.z as f32], normal: n3, uv: [1.0, 0.0] },
                Vertex { pos: [c.x as f32, top_y, c.z as f32], normal: n3, uv: [1.0, 1.0] },
                Vertex { pos: [a.x as f32, top_y, a.z as f32], normal: n3, uv: [0.0, 1.0] },
            );
        }
    }

    fn flush(self, mut insert: impl FnMut(Point2, MeshData)) {
        for (_, batches) in self.sectors {
            for (anchor, mesh) in batches {
                if !mesh.is_empty() {
                    insert(anchor, mesh);
                }
            }
        }
    }
}

fn building_near_drivable_network(
    prep: &PreparedBuilding,
    radius: f64,
    grid: &RoadSpatialGrid<'_>,
) -> bool {
    let cs = grid.cell_size;
    let cx0 = ((prep.min_x - radius) / cs).floor() as i32;
    let cx1 = ((prep.max_x + radius) / cs).floor() as i32;
    let cz0 = ((prep.min_z - radius) / cs).floor() as i32;
    let cz1 = ((prep.max_z + radius) / cs).floor() as i32;
    for cz in cz0..=cz1 {
        for cx in cx0..=cx1 {
            let x_probe = (cx as f64 + 0.5) * cs;
            let z_probe = (cz as f64 + 0.5) * cs;
            for &seg_idx in grid.candidates_at(x_probe, z_probe) {
                let seg = &grid.segments[seg_idx as usize];
                let a = seg.a.xz();
                let b = seg.b.xz();
                if closest_point_on_segment(prep.centroid, a, b).0 <= radius
                    || prep
                        .poly
                        .iter()
                        .any(|&p| closest_point_on_segment(p, a, b).0 <= radius)
                {
                    return true;
                }
            }
        }
    }
    false
}

impl MeshGenerator {
    pub fn new(config: MeshGenConfig) -> Self {
        Self {
            config,
            street: StreetAnnotations::default(),
            water: WaterInput::default(),
            walls: Vec::new(),
            castle_walls: Vec::new(),
            shops: BTreeMap::new(),
            paved_areas: Vec::new(),
            centre_line_absent: Vec::new(),
            centre_line_worn: Vec::new(),
            barriers: BarrierTotals::default(),
            delineators: DelineatorTotals::default(),
            paved_area_plan: Mutex::new(None),
            open_world: Vec::new(),
            ai_loop: Vec::new(),
            region: &region_style::TEMPERATE,
        }
    }

    /// Biondas and bionda meters laid by the last `generate` call.
    pub fn barrier_report(&self) -> BarrierReport {
        self.barriers.report()
    }

    /// White edge posts placed by the last `generate` call, and why the rest were left out.
    pub fn delineator_report(&self) -> DelineatorReport {
        self.delineators.report()
    }

    /// The car parks and squares of the last `generate` call, to hold the ground down again where
    /// the surface core rebuilds it after generation.
    pub fn paved_area_plan(&self) -> Option<PavedAreaPlan> {
        self.paved_area_plan
            .lock()
            .ok()
            .and_then(|plan| plan.clone())
    }

    /// Attaches OSM street annotations that refine urban geometry (acera, pasos, ceda el paso).
    pub fn with_street_annotations(mut self, street: StreetAnnotations) -> Self {
        self.street = street;
        self
    }

    /// Attaches the water features OSM knows about: their beds are dug into the terrain and
    /// their sheets are laid over the bed.
    pub fn with_water(mut self, water: WaterInput) -> Self {
        self.water = water;
        self
    }

    /// Says which buildings hold a business, and what its board reads.
    pub fn with_shops(mut self, shops: BTreeMap<u64, crate::shopfront::ShopSign>) -> Self {
        self.shops = shops;
        self
    }

    /// Attaches perimeter walls (fincas, farmyards, `barrier=wall`) to extrude inside the corridor.
    pub fn with_walls(mut self, walls: Vec<WallInput>) -> Self {
        self.walls = walls;
        self
    }

    /// Attaches fortification walls (`barrier=city_wall`) to extrude inside the corridor as thick,
    /// crenellated stone curtains.
    pub fn with_castle_walls(mut self, walls: Vec<WallInput>) -> Self {
        self.castle_walls = walls;
        self
    }

    /// Attaches the car parks and squares (`amenity=parking`, `place=square`) beside the road.
    pub fn with_paved_areas(mut self, areas: Vec<PavedAreaInput>) -> Self {
        self.paved_areas = areas;
        self
    }

    /// Attaches the stretches where the aerial photo shows no centre line, as route-distance ranges
    /// in meters. The centre line OSM implies is not painted there; edge lines are untouched.
    pub fn with_centre_line_absent(mut self, stretches: Vec<(f64, f64)>) -> Self {
        self.centre_line_absent = stretches;
        self
    }

    /// Attaches the stretches where the aerial photo shows the centre paint worn, as route-distance
    /// ranges in meters and a wear level `0.0` (crisp) .. `1.0` (almost gone).
    pub fn with_centre_line_worn(mut self, stretches: Vec<(f64, f64, f32)>) -> Self {
        self.centre_line_worn = stretches;
        self
    }

    /// The polygon of an open world, in local metres: the area it builds at full quality. Empty
    /// for a stage, whose requested area is its route, and for an open world without a polygon.
    pub fn with_open_world(mut self, polygon: Vec<Point2>) -> Self {
        self.open_world = polygon;
        self
    }

    /// The closed walk the AI line of an open world follows (`[crate::ai_loop::plan_ai_loop]`).
    ///
    /// The line of a stage and of a circuit is their route and does not come from here; this is
    /// what the AI drives in an open world, where there is no route to follow.
    pub fn with_ai_loop(mut self, steps: Vec<AiLoopStep>) -> Self {
        self.ai_loop = steps;
        self
    }

    /// The bands this generator draws around the requested area of `solved`: the route of a
    /// stage, or the polygon of an open world (see [`crate::reach`]).
    pub fn reach(&self, solved: &SolvedTrack) -> Reach {
        reach_of(solved, &self.open_world)
    }

    /// Roofs and walls of the place the scene stands in, from its latitude and longitude
    /// ([`crate::region_style::style_at`]).
    ///
    /// Without it the generator draws the tiled roof and the mixed palette it has always drawn,
    /// which is right for most of the country and wrong for the islands and the south-east coast.
    pub fn with_site(mut self, lat: f64, lon: f64) -> Self {
        self.region = region_style::style_at(lat, lon);
        self
    }

    /// The town the route runs through, station by station: the streets that carry a pavement and
    /// the houses that front them, joined into one stretch across the short gaps between them.
    ///
    /// This is the walk the audit does from the meshes it finds, with the same reaches and the same
    /// gap, so the two agree by construction (see [`crate::town`]).
    fn town_mask(
        &self,
        samples: &[Sample3D],
        houses: &HouseGrid<'_>,
        urban_areas: &[Vec<Point2>],
    ) -> TownMask {
        let total = samples.last().map_or(0.0, |sample| sample.distance_2d);
        let stations = (total / TOWN_STATION_M).floor() as usize + 1;
        let mut mask = TownMask::stations(stations, TOWN_STATION_M);
        for index in 0..stations {
            let sample = sample_3d_at_distance(samples, index as f64 * TOWN_STATION_M);
            let point = sample.pos.xz();
            if houses.any_within(point, TOWN_HOUSE_REACH_M) || self.kerbed(&sample, urban_areas) {
                mask.mark(index);
            }
        }
        mask.close_gaps(crate::town::TOWN_GAP_M);
        mask
    }

    /// Whether the road of `sample` carries a kerb on either side.
    ///
    /// The kerb is the other half of a street: the audit reads it out of the pavement meshes, so
    /// the generator asks the same question of the same tags before it plants an edge post.
    fn kerbed(&self, sample: &Sample3D, urban_areas: &[Vec<Point2>]) -> bool {
        if sample.is_bridge || sample.is_tunnel {
            return false;
        }
        let widths = self.street.sidewalk_widths_for_edge(
            sample.edge_idx,
            sample.way_id,
            sample.kind,
            point_is_urban(sample.pos.xz(), urban_areas),
        );
        widths[0] > 0.0 || widths[1] > 0.0
    }

    /// Generate all 3D geometry chunks, AI splines, and TV cameras for a solved track.
    pub fn generate(
        &self,
        graph: &RoadGraph,
        solved: &SolvedTrack,
        elevations: &ElevationSolution,
        terrain: &dyn TerrainSampler,
        buildings: &[BuildingInput],
    ) -> GeneratedScene {
        self.barriers.reset();
        self.delineators.reset();
        let mut chunk_map: BTreeMap<(i32, i32), Vec<MeshData>> = BTreeMap::new();

        let mut route_samples_3d =
            self.resolve_centerline_3d(graph, &solved.centerline, elevations);

        let is_corridor_mode = solved.mode != SolvedModeKind::FreeRoam;
        // Hasta dónde se construye de verdad, dónde empieza lo barato y dónde está el tope.
        // Todo lo que sigue se cuelga de esto: la calzada, la cinta y las vallas.
        let reach = self.reach(solved);
        let main_edges: HashSet<usize> = solved.centerline.iter().map(|s| s.edge_idx).collect();
        // Donde la ruta gira no se peralta: el peralte de un giro cerrado levantaba el borde
        // 20 cm y la vía que sigue de largo se encontraba una losa a distinta altura. La ruta
        // que atraviesa el cruce sin girar conserva el suyo.
        let junctions = route_turn_junctions(graph, &main_edges);
        flatten_banks_near_junctions(&mut route_samples_3d, &junctions);
        // Lo que el conductor ve a lo largo de la ruta decide dónde puede adelantar, y con eso la
        // línea central de cada sentido. Solo la ruta resuelta tiene un eje continuo que medir: en
        // modo libre cada arista se pinta con la regla de curvatura.
        let sight_solid = if is_corridor_mode {
            Some(self.sight_solid(&route_samples_3d, terrain, buildings))
        } else {
            None
        };
        // Los cruces laterales siguen unos 40 m y se cierran con una valla; el resto de la vía lo
        // pone el paisaje como decorado. Las aristas recortadas se ven solo hasta la valla.
        // En un mundo abierto la zona pedida es su polígono y el reparto es el mismo: lo que
        // entra en la banda de calidad completa se dibuja de verdad, el resto lo pone la cinta.
        let side_stubs = if is_corridor_mode {
            crate::landscape::plan_side_stubs(graph, &main_edges, elevations, &reach)
        } else {
            crate::landscape::plan_open_world_ways(graph, elevations, &reach)
        };
        let trimmed_elevations;
        let elevations = if side_stubs.trims.is_empty() {
            elevations
        } else {
            trimmed_elevations = crate::landscape::trimmed_elevations(elevations, &side_stubs);
            &trimmed_elevations
        };
        let branch_edges = side_stubs.edges.clone();
        let active_edges: Option<HashSet<usize>> = if is_corridor_mode {
            let mut set = main_edges.clone();
            set.extend(branch_edges.iter().copied());
            Some(set)
        } else if reach.is_bounded() {
            // Un mundo abierto con polígono dibuja de verdad solo lo que cae en su banda de
            // calidad completa: el resto lo pone la cinta, que es lo que abarata el borde.
            Some(branch_edges.iter().copied().collect())
        } else {
            None
        };

        // Build surface road segments & spatial grid + multi-edge junction nodes (undirected so
        // one-way approaches also register cleanly) BEFORE emitting road corridors.
        let surface_segments = collect_surface_road_segments(
            graph,
            elevations,
            &route_samples_3d,
            active_edges.as_ref(),
            is_corridor_mode,
            &main_edges,
        );
        let step = self.config.terrain_step_m.max(2.0);
        // El relleno de un terraplén puede alejarse del borde más de 24 m; el terreno de esa
        // franja tiene que seguir estampado o queda un escalón entre la carretera y el monte.
        let query_pad = 48.0_f64.max(step * 1.15) + 0.5;
        let road_spatial_grid = RoadSpatialGrid::new(&surface_segments, 32.0, query_pad);
        let bridge_segments = collect_bridge_segments(
            graph,
            elevations,
            &route_samples_3d,
            None,
            false,
            &main_edges,
        );
        let bridge_spatial_grid = RoadSpatialGrid::new(&bridge_segments, 32.0, 12.0);
        // The buildings that stand within reach of what is drawn: the rest of the box is out of the
        // corridor and never extruded. The town the route runs through is read from them before
        // the corridor is laid, because where a street begins decides where an edge post does not go.
        let active_buildings: Vec<&BuildingInput> = buildings
            .iter()
            .filter(|b| {
                if !is_corridor_mode || b.polygon.is_empty() {
                    return true;
                }
                let n = b.polygon.len() as f64;
                let (sx, sz) = b.polygon.iter().fold((0.0, 0.0), |(ax, az), p| (ax + p.x, az + p.z));
                tile_near_road(sx / n, sz / n, sx / n, sz / n, 260.0, &road_spatial_grid)
            })
            .collect();
        let town_houses = HouseGrid::new(active_buildings.iter().copied(), 60.0);
        let town = if is_corridor_mode && route_samples_3d.len() >= 2 {
            Some(self.town_mask(&route_samples_3d, &town_houses, &self.street.urban_areas))
        } else {
            None
        };
        // El agua se cubica aquí y no antes: la lámina tiene que quedar por debajo del firme de
        // la calzada que la bordea, y para eso hace falta la superficie de las vías ya resuelta.
        // Bajo los tableros de puentes bajos la malla nueva rebaja el cauce hasta
        // `UNDER_DECK_CLEARANCE_M` por debajo del tablero, así que el agua también tiene que ver
        // esa cota para no quedar flotando ni meterse en la losa.
        let water_plan = if self.water.is_empty() {
            None
        } else {
            // Los cauces que cruzan una vía sin puente van por un caño: ni lámina ni zanja ahí.
            let culverts = crate::water::culvert_crossings(&self.water, graph);
            let deck = |x: f64, z: f64| {
                surface_road_at(x, z, &road_spatial_grid).map(|(road_y, d, half)| (road_y, d - half))
            };
            let water_terrain = UnderBridgeTerrain {
                terrain,
                bridges: &bridge_spatial_grid,
            };
            Some(WaterPlan::build_with_culverts_and_decks(
                &self.water,
                &water_terrain,
                culverts,
                &deck,
            ))
        };
        // La ortofoto va normalizada a la caja del terreno; los bordes de hierba usan la misma
        // caja para que la hierba del talud sea la misma que la del terreno de al lado.
        let terrain_uv = self
            .terrain_bounds(graph, &road_spatial_grid, is_corridor_mode)
            .map(|(_, uv)| uv)
            .unwrap_or([0.0, 0.0, 1.0, 1.0]);
        let mut node_drivable_stats: HashMap<u64, (usize, f64)> = HashMap::new();
        for edge in &graph.edges {
            if !edge.kind.is_drivable() {
                continue;
            }
            if active_edges
                .as_ref()
                .is_some_and(|act| !act.contains(&edge.idx))
            {
                continue;
            }
            let w = edge.width_m as f64;
            for nid in [edge.from_node, edge.to_node] {
                let entry = node_drivable_stats.entry(nid).or_insert((0, 4.0));
                entry.0 += 1;
                entry.1 = entry.1.max(w);
            }
        }
        let eligible_surface_nids =
            collect_eligible_surface_junctions(graph, elevations, active_edges.as_ref());
        let junction_groups = graph.group_junctions(
            active_edges.as_ref(),
            Some(&eligible_surface_nids),
            None,
            DEFAULT_JUNCTION_CLUSTER_M,
            MAX_JUNCTION_GROUP_SPAN_M,
        );
        let grouped_node_ids: HashSet<u64> = junction_groups
            .iter()
            .filter(|g| g.node_ids.len() >= 2)
            .flat_map(|g| g.node_ids.iter().copied())
            .collect();
        let mut platforms = build_junction_platforms(
            graph,
            elevations,
            &junction_groups,
            &route_samples_3d,
            is_corridor_mode,
            &main_edges,
            terrain,
        );
        let give_ways = self.collect_give_way_points(graph);
        // En el orden del grafo, no en el del mapa de cuentas: la lista acaba decidiendo dónde
        // caen discos, cebreados y balizas, y el orden de un mapa de hash cambia por proceso.
        let junction_nodes: Vec<(Point2, f64)> = graph
            .nodes
            .iter()
            .filter_map(|(&nid, node)| {
                let &(deg, max_w) = node_drivable_stats.get(&nid)?;
                // Degree-2 nodes are OSM way splits (tag changes along one road), not junctions.
                if deg < 3 {
                    return None;
                }
                Some((node.pos, max_w))
            })
            .collect();

        // 1. Road ribbons, markings, shoulders, guardrails, bridge piers & junction discs
        // La línea de la IA se calcula sobre las mismas secciones que se dibujan: si saliera del
        // eje suavizado y la calzada de la polilínea de la vía, iría flotando sobre el firme.
        let mut ai_samples: Option<Vec<Sample3D>> = None;
        let mut stitched_branch_segments: Vec<SurfaceRoadSegment> = Vec::new();
        let mut stitched_branch_edges: HashSet<usize> = HashSet::new();
        if !is_corridor_mode {
            for edge in &graph.edges {
                if !edge.kind.is_drivable() {
                    continue;
                }
                // En un mundo abierto con polígono solo se dibuja la calzada de su banda de
                // calidad completa; lo de fuera es la cinta del paisaje.
                if active_edges
                    .as_ref()
                    .is_some_and(|active| !active.contains(&edge.idx))
                {
                    continue;
                }
                let Some(samples) = self.open_world_corridor_samples(edge, elevations, &road_spatial_grid) else {
                    continue;
                };
                if ai_samples.is_none() && main_edges.contains(&edge.idx) {
                    ai_samples = Some(samples.clone());
                }
                let tag = format!("edge_{}", edge.idx);
                self.emit_road_corridor(
                    &samples,
                    false,
                    edge.bridge || edge.layer > 0,
                    edge.tunnel || edge.layer < 0,
                    false,
                    None,
                    terrain,
                    water_plan.as_ref(),
                    &road_spatial_grid,
                    &junction_nodes,
                    &mut platforms,
                    &self.street.urban_areas,
                    &give_ways,
                    terrain_uv,
                    &mut chunk_map,
                    &tag,
                    None,
                );
                self.emit_sidewalks(
                    &samples,
                    &tag,
                    &self.street.urban_areas,
                    &junction_nodes,
                    &platforms,
                    &road_spatial_grid,
                    terrain,
                    &mut chunk_map,
                );
            }
        } else {
            self.emit_road_corridor(
                &route_samples_3d,
                solved.is_closed_loop,
                false,
                false,
                true,
                sight_solid.as_ref(),
                terrain,
                water_plan.as_ref(),
                &road_spatial_grid,
                &junction_nodes,
                &mut platforms,
                &self.street.urban_areas,
                &give_ways,
                terrain_uv,
                &mut chunk_map,
                "main",
                town.as_ref(),
            );
            self.emit_sidewalks(
                &route_samples_3d,
                "main",
                &self.street.urban_areas,
                &junction_nodes,
                &platforms,
                &road_spatial_grid,
                terrain,
                &mut chunk_map,
            );

            // Emit connected natural crossroads and secondary branches (up to 2-3 hops / <= 260m)
            // instead of slicing intersections flat at the main route edge.
            for e_idx in branch_edges {
                let edge = &graph.edges[e_idx];
                let Some(pts3) = elevations.edge_points.get(edge.idx) else {
                    continue;
                };
                let mut samples = build_edge_samples(
                    pts3,
                    edge,
                    edge.width_m,
                    edge.surface,
                    edge.kind,
                    edge.bridge || edge.layer > 0,
                    edge.tunnel || edge.layer < 0,
                );
                flatten_banks_near_junctions(&mut samples, &junctions);
                // En modo corredor la ruta principal manda: el ramal se cose a ella aunque su
                // jerarquía no sea menor, para que la junta no dé un escalón.
                refine_samples_near_ends(&mut samples, JUNCTION_STITCH_M, 2.0);
                if !(edge.bridge || edge.layer > 0 || edge.tunnel || edge.layer < 0) {
                    stitch_to_other_roads(
                        &mut samples,
                        edge.idx,
                        road_class(edge.kind),
                        edge.width_m as f64 * 0.5,
                        &road_spatial_grid,
                        true,
                    );
                }
                if !(edge.bridge || edge.layer > 0) {
                    stitched_branch_edges.insert(edge.idx);
                    let hw = f64::from(edge.width_m) * 0.5;
                    let cls = road_class(edge.kind);
                    let urban = edge.kind.is_urban();
                    for w in samples.windows(2) {
                        let (a, b) = (w[0].pos, w[1].pos);
                        stitched_branch_segments.push(SurfaceRoadSegment {
                            a,
                            b,
                            half_width: hw,
                            edge_idx: edge.idx,
                            bank_rad: 0.5 * (w[0].bank_rad + w[1].bank_rad),
                            oneway: edge.oneway,
                            urban,
                            class: cls,
                            priority: give_way_rank(edge.kind),
                            is_main: false,
                            is_asphalt: edge.surface == RoadSurfaceType::Asphalt,
                            dir: b.xz().sub(a.xz()).normalized(),
                        });
                    }
                }
                let tag = format!("branch_{}", edge.idx);
                self.emit_road_corridor(
                    &samples,
                    false,
                    edge.bridge || edge.layer > 0,
                    edge.tunnel || edge.layer < 0,
                    false,
                    None,
                    terrain,
                    water_plan.as_ref(),
                    &road_spatial_grid,
                    &junction_nodes,
                    &mut platforms,
                    &self.street.urban_areas,
                    &give_ways,
                    terrain_uv,
                    &mut chunk_map,
                    &tag,
                    None,
                );
                self.emit_sidewalks(
                    &samples,
                    &tag,
                    &self.street.urban_areas,
                    &junction_nodes,
                    &platforms,
                    &road_spatial_grid,
                    terrain,
                    &mut chunk_map,
                );
            }
        }

        // Valla de «carretera cortada» donde se corta cada ramal lateral, y en el tope de la
        // banda degradada de cada vía que se aleja: es la misma valla y el mismo cierre.
        let rings = crate::roundabouts::graph_rings(graph);
        for (idx, bar) in side_stubs.barriers.iter().enumerate() {
            // Never a fence in a roundabout.
            if rings.iter().any(|r| r.holds([bar.pos.x, bar.pos.z], 7.0)) {
                continue;
            }
            let name = format!("1WALL_barrier_{idx}");
            // The end of an open world is a concrete barrier, seen from far; a branch of a
            // stage keeps the works fence.
            let barrier = if solved.mode == SolvedModeKind::FreeRoam {
                crate::band_end::build_band_wall(&name, bar)
            } else {
                crate::landscape::build_closure_barrier(&name, bar)
            };
            self.insert_mesh(bar.pos.xz(), barrier, &mut chunk_map);
        }

        // El ramal de un cruce que lleva al coche por donde la etapa no va se cierra en su boca:
        // la valla se ve desde la llegada, no deja hueco para rodearla y el cartel de flecha la
        // anuncia. La boca de una pista estrecha sigue siendo del cruce, así que su valla queda
        // más adentro.
        if is_corridor_mode {
            let guidance =
                crate::route_guidance::plan_route_guidance(graph, &solved.centerline, &main_edges);
            let route = route_keep_out(&route_samples_3d, true);
            for (junction_idx, junction) in guidance.iter().enumerate() {
                for (arm_idx, arm) in junction.arms.iter().enumerate() {
                    if arm.fence.is_none() {
                        continue;
                    }
                    // Against the carriageway as it is drawn, not only as it was solved.
                    let Some(spot) = arm.fit_fence(&route) else {
                        continue;
                    };
                    // Never a fence in a roundabout.
                    let spot_at = [spot.pos.x, spot.pos.z];
                    if rings.iter().any(|r| r.holds(spot_at, 7.0)) {
                        continue;
                    }
                    // One fence to a branch: the one where the branch is cut off is enough.
                    if side_stubs.barriers.iter().any(|bar| {
                        arm.path
                            .windows(2)
                            .any(|w| closest_point_on_segment(bar.pos.xz(), w[0], w[1]).0 < 6.0)
                            && junction.node.dist(bar.pos.xz()) < 90.0
                    }) {
                        continue;
                    }
                    // A fence past the point where the arm's road stops would stand in a field.
                    if side_stubs
                        .trims
                        .get(&arm.edge_idx)
                        .is_some_and(|trim| junction.node.dist(spot.pos) > trim.keep_len_m + 1.0)
                    {
                        continue;
                    }
                    let y = arm
                        .path_edges
                        .iter()
                        .filter_map(|&e| {
                            let gap = graph.edges.get(e)?.points.windows(2).map(|w| {
                                spot.pos.dist(w[0]) + spot.pos.dist(w[1]) - w[0].dist(w[1])
                            });
                            Some((e, gap.fold(f64::INFINITY, f64::min)))
                        })
                        .min_by(|a, b| a.1.total_cmp(&b.1))
                        .and_then(|(e, _)| elevations.sample_edge_y_at_point(e, spot.pos))
                        .or_else(|| elevations.node_elevations.get(&junction.node_id).copied())
                        .unwrap_or(0.0);
                    let barrier = crate::landscape::build_closure_barrier(
                        &format!("1WALL_barrier_arm_{junction_idx}_{arm_idx}"),
                        &crate::landscape::StubBarrier {
                            pos: Point3::new(spot.pos.x, y, spot.pos.z),
                            outward: spot.direction,
                            width_m: arm.width_m + crate::route_guidance::ARM_FENCE_EXTRA_M,
                        },
                    );
                    self.insert_mesh(spot.pos, barrier, &mut chunk_map);
                }
            }
        }

        // Smooth asphalt intersection discs & grouped junction platforms
        self.emit_junction_discs(
            graph,
            elevations,
            active_edges.as_ref(),
            &route_samples_3d,
            &main_edges,
            &road_spatial_grid,
            &grouped_node_ids,
            &mut platforms,
            is_corridor_mode,
            terrain,
            &mut chunk_map,
        );

        // 2. Racing kerbs (sidewalks are emitted alongside each road corridor)
        self.emit_racing_kerbs(solved, &route_samples_3d, &mut chunk_map);

        // 3. Start / finish gantries
        self.emit_gantries(solved, &route_samples_3d, terrain, &self.street.urban_areas, &mut chunk_map);

        // 4. Stitched terrain chunks (fine resolution near roads, progressive corridor/outskirts LOD)
        // En modo corredor los ramales se cosen después de construir `road_spatial_grid`; el terreno
        // tiene que estamparse contra esa cota ya cosida y no contra la rasante cruda del ramal.
        let terrain_surface_segments: Vec<SurfaceRoadSegment> =
            if stitched_branch_segments.is_empty() {
                Vec::new()
            } else {
                let mut segs: Vec<SurfaceRoadSegment> = surface_segments
                    .iter()
                    .filter(|s| s.is_main || !stitched_branch_edges.contains(&s.edge_idx))
                    .map(|s| SurfaceRoadSegment {
                        a: s.a,
                        b: s.b,
                        half_width: s.half_width,
                        edge_idx: s.edge_idx,
                        bank_rad: s.bank_rad,
                        oneway: s.oneway,
                        urban: s.urban,
                        class: s.class,
                        priority: s.priority,
                        is_main: s.is_main,
                        is_asphalt: s.is_asphalt,
                        dir: s.dir,
                    })
                    .collect();
                segs.extend(stitched_branch_segments);
                segs
            };
        let terrain_grid_storage;
        let terrain_grid = if terrain_surface_segments.is_empty() {
            &road_spatial_grid
        } else {
            terrain_grid_storage =
                RoadSpatialGrid::new(&terrain_surface_segments, 32.0, query_pad);
            &terrain_grid_storage
        };
        // Car parks and squares: their tops are solved before the terrain, so the ground under
        // them can be held below and never pokes through.
        let route_points: Vec<Point2> = solved.centerline.iter().map(|s| s.pos).collect();
        let paved_areas = self.solve_paved_areas(
            graph,
            elevations,
            &route_points,
            terrain_grid,
            is_corridor_mode,
            terrain,
        );
        self.emit_stitched_terrain(
            graph,
            terrain_grid,
            &platforms,
            &bridge_spatial_grid,
            is_corridor_mode,
            &reach,
            terrain,
            water_plan.as_ref(),
            paved_areas.as_ref(),
            &mut chunk_map,
        );
        // 4b. Water sheets over the beds the terrain just gave up
        if let Some(plan) = &water_plan {
            self.emit_water_sheets(plan, &mut chunk_map);
        }

        // 4c. Farm irrigation ditches: the raised concrete U that carries water to the fields.
        // They are not dug into the ground, so they are not part of the terrain pass.
        if let Some(plan) = &water_plan {
            emit_ditch_channels(plan, self.config.cell_size_m, &mut chunk_map);
        }

        // 5. Extruded 3D buildings & ambient street-parked cars (culled to active corridor when not FreeRoam)
        let mut prepared_buildings: Vec<PreparedBuilding> = active_buildings
            .iter()
            .map(|b| prepare_building(b, terrain))
            .collect();
        // A house mapped over the edge of the route is pulled back off it; one mapped in the
        // middle of the road is not built.
        if is_corridor_mode {
            let route = route_keep_out(&route_samples_3d, false);
            for prep in &mut prepared_buildings {
                prep.keep_off(&route);
            }
        }
        for (b, prep) in active_buildings.iter().zip(prepared_buildings.iter_mut()) {
            seat_building_on_street(b, prep, &road_spatial_grid, terrain);
        }
        // A house mapped twice is built once.
        let copies: Vec<bool> = {
            let cover = building_cover(&prepared_buildings);
            (0..prepared_buildings.len()).map(|i| cover.is_duplicate(i)).collect()
        };
        for (prep, copy) in prepared_buildings.iter_mut().zip(copies) {
            if copy {
                prep.poly.clear();
            }
        }
        let cover = building_cover(&prepared_buildings);
        let party_walls = detect_party_walls(&prepared_buildings);
        let mut bldg_colliders = BuildingCollisionBatcher::default();
        for (idx, (b, prep)) in active_buildings.iter().zip(prepared_buildings.iter()).enumerate() {
            if prep.poly.len() >= 3 {
                self.emit_building(
                    b,
                    prep,
                    &party_walls[idx],
                    (&cover, idx),
                    &road_spatial_grid,
                    terrain,
                    &mut chunk_map,
                );
                // One drives under a canopy: its pillars carry their own collision.
                if !crate::fuel_station::is_canopy(b)
                    && building_near_drivable_network(
                        prep,
                        crate::landscape::ROAD_NETWORK_RADIUS_M,
                        &road_spatial_grid,
                    )
                {
                    bldg_colliders.push_building(prep);
                }
            }
        }
        bldg_colliders.flush(|anchor, mesh| self.insert_mesh(anchor, mesh, &mut chunk_map));
        self.emit_walls(
            graph,
            is_corridor_mode,
            &road_spatial_grid,
            terrain,
            &mut chunk_map,
        );
        // A parked car is a model, and there is none: two boxes textured with asphalt read as a
        // block of tarmac dropped in the lane, not as a car. Until the scene can afford a car worth
        // looking at, the street carries no ambient cars at all.

        // Ninguna malla ajena a la calzada, las marcas o las plataformas de cruce puede quedar por
        // encima de la calzada principal en su anchura (ni ramales/taludes en la intersección).
        if is_corridor_mode && !route_samples_3d.is_empty() {
            Self::clear_route_carriageway_overlays(&route_samples_3d, &mut chunk_map);
        }

        // Los aparcamientos y las plazas van después del recorte: son superficie rodada como la
        // calzada y no entran en la regla que barre lo que asoma sobre ella.
        if let Some(plan) = &paved_areas {
            // El terreno ya se estampó bajo la losa, pero la hierba del arcén y la cara del talud
            // salen de la sección de la vía y no saben de ella: se hunden antes de repartirlas.
            plan.sink_ground(&mut chunk_map);
            for mesh in plan.meshes() {
                let anchor = mesh
                    .vertices
                    .iter()
                    .fold(None, |acc: Option<Point2>, v| {
                        let p = Point2::new(f64::from(v.pos[0]), f64::from(v.pos[2]));
                        Some(acc.map_or(p, |a| Point2::new(0.5 * (a.x + p.x), 0.5 * (a.z + p.z))))
                    })
                    .unwrap_or(Point2::new(0.0, 0.0));
                self.insert_mesh(anchor, mesh, &mut chunk_map);
            }
        }

        // Nothing built beside the route may reach into it, whichever pass of it it is.
        if is_corridor_mode {
            let route = route_keep_out(&route_samples_3d, true);
            for meshes in chunk_map.values_mut() {
                route.clear_finished_meshes(meshes);
            }
        }

        // La hierba se reparte por loseta antes de empaquetar: cada trozo de talud, cuneta o
        // arcén lleva la ortofoto de la baldosa en la que cae, no una textura global.
        Self::retile_grass_meshes(&mut chunk_map, self.config.cell_size_m.max(20.0));
        // Y lo que lleva el nombre de la baldosa entera (la banda de un cauce) sigue el mismo
        // corte, para que no quede una foto de celda entera conviviendo con las de sus cuartos.
        Self::split_whole_cell_tiles(&mut chunk_map, self.config.cell_size_m.max(20.0));

        let chunks = chunk_map
            .into_iter()
            .map(|((cx, cz), meshes)| GeneratedChunk {
                cell_x: cx,
                cell_z: cz,
                origin: [
                    (cx as f64 * self.config.cell_size_m) as f32,
                    0.0,
                    (cz as f64 * self.config.cell_size_m) as f32,
                ],
                meshes,
            })
            .collect();

        // 6. AI splines
        // Un mundo abierto con recorrido propio: la línea es el bucle que se le dio, montado con las
        // mismas secciones que dibujan sus calzadas y cerrado sobre sí mismo, que es lo que la IA
        // conduce, lo que mide el mapa y lo que cuenta el cronómetro.
        let loop_samples = self.ai_loop_samples(graph, elevations, &road_spatial_grid);
        let (ai_source, ai_closed): (&[Sample3D], bool) = match loop_samples.as_deref() {
            Some(samples) => (samples, true),
            None => (
                ai_samples.as_deref().unwrap_or(&route_samples_3d),
                solved.is_closed_loop,
            ),
        };
        // La línea de un mundo abierto va por su mano (ver `AI_LOOP_LANE_M`); la de una etapa o un
        // circuito es la del eje de su ruta y no se toca.
        let lane_m = if loop_samples.is_some() {
            crate::ai_loop::AI_LOOP_LANE_M
        } else {
            0.0
        };
        let ai_fast_lane = self.compute_ai_spline(ai_source, ai_closed, lane_m);

        // 7. TV cameras
        // En un mundo abierto las cámaras van sobre la misma línea que la repetición sigue: los
        // tramos de `cameras.ini` son fracciones de la línea, no de la vía del aparcamiento.
        let tv_cameras = self.place_tv_cameras(ai_source, terrain);

        // The plan of the paving outlives this call: the pipeline's surface core rebuilds the
        // ground afterwards and has to hold it under the same slabs.
        if let Ok(mut slot) = self.paved_area_plan.lock() {
            *slot = paved_areas;
        }

        GeneratedScene {
            chunks,
            ai_fast_lane,
            tv_cameras,
            water: water_plan,
        }
    }

    fn cell_of(&self, pt: Point2) -> (i32, i32) {
        let cs = self.config.cell_size_m.max(10.0);
        (
            (pt.x / cs).floor() as i32,
            (pt.z / cs).floor() as i32,
        )
    }

    /// Solves the car parks and squares of this scene against the carriageways they touch.
    ///
    /// Only the corridor's own carriageways are meshed as road in a stage or a circuit; the rest
    /// of the village is painted by the landscape pass from the same edge graph, so those
    /// streets reach a slab too, as long as they stand near the route (see
    /// [`PavedAreaPlan::build_with_network`]).
    fn solve_paved_areas(
        &self,
        graph: &RoadGraph,
        elevations: &ElevationSolution,
        route: &[Point2],
        terrain_grid: &RoadSpatialGrid<'_>,
        is_corridor_mode: bool,
        terrain: &dyn TerrainSampler,
    ) -> Option<PavedAreaPlan> {
        if self.paved_areas.is_empty() {
            return None;
        }
        let roads: Vec<RoadSample> = terrain_grid
            .segments
            .iter()
            .map(|seg| RoadSample {
                a: seg.a.xz(),
                b: seg.b.xz(),
                ya: seg.a.y,
                yb: seg.b.y,
                half_width: seg.half_width,
                bank_rad: seg.bank_rad,
                oneway: seg.oneway,
            })
            .collect();
        if !is_corridor_mode {
            return Some(PavedAreaPlan::build(&self.paved_areas, &roads, terrain));
        }
        // The decorated streets: what the landscape pass draws, so a slab on one of them sits on
        // a surface that exists. Their height is never asked for (a slab joins the corridor's own
        // carriageways), only where they run.
        let network: Vec<RoadSample> = graph
            .edges
            .iter()
            .filter(|edge| edge.kind.is_drivable() && !edge.bridge && !edge.tunnel && edge.layer == 0)
            .filter_map(|edge| elevations.edge_points.get(edge.idx).map(|pts| (edge, pts)))
            .flat_map(|(edge, pts)| {
                pts.windows(2).map(move |w| RoadSample {
                    a: w[0].xz(),
                    b: w[1].xz(),
                    ya: 0.0,
                    yb: 0.0,
                    half_width: f64::from(edge.width_m) * 0.5,
                    bank_rad: 0.0,
                    oneway: edge.oneway,
                })
            })
            .collect();
        let band = RouteBand::new(route);
        Some(PavedAreaPlan::build_with_network(
            &self.paved_areas,
            &roads,
            &network,
            Some(&band),
            terrain,
        ))
    }

    fn insert_mesh(
        &self,
        anchor: Point2,
        mesh: MeshData,
        chunk_map: &mut BTreeMap<(i32, i32), Vec<MeshData>>,
    ) {
        if mesh.is_empty() {
            return;
        }
        let cell = self.cell_of(anchor);
        chunk_map.entry(cell).or_default().push(mesh);
    }

    fn resolve_centerline_3d(
        &self,
        graph: &RoadGraph,
        centerline: &[CenterlineSample],
        elevations: &ElevationSolution,
    ) -> Vec<Sample3D> {
        let n = centerline.len();
        if n == 0 {
            return Vec::new();
        }
        let raw_y: Vec<f64> = centerline
            .iter()
            .map(|s| {
                elevations
                    .sample_edge_y_at_point(s.edge_idx, s.pos)
                    .unwrap_or(0.0)
            })
            .collect();
        let stations: Vec<f64> = centerline.iter().map(|s| s.distance_m).collect();
        let raw_y = smooth_route_profile(
            &raw_y,
            &stations,
            &route_profile_pins(graph, centerline, elevations),
        );

        // Peralte de la Norma 3.1-IC según el radio de cada sección, desarrollado a lo largo del
        // eje con un gradiente acotado: la entrada y la salida de la curva son rampas continuas,
        // no un escalón de una sección a la siguiente.
        let raw_bank: Vec<f64> = centerline
            .iter()
            .map(|s| peralte_rad(s.curvature, s.kind))
            .collect();
        let bank_distances: Vec<f64> = centerline.iter().map(|s| s.distance_m).collect();
        let banks = smooth_peralte(&raw_bank, &bank_distances, MAX_PERALTE_GRAD_RAD_PER_M);

        let mut out: Vec<Sample3D> = Vec::with_capacity(n);
        let mut dist_3d = 0.0;
        for i in 0..n {
            let s = &centerline[i];
            let pos = Point3::new(s.pos.x, raw_y[i], s.pos.z);
            if i > 0 {
                dist_3d += out[i - 1].pos.dist(pos);
            }
            let prev_p = if i > 0 {
                Point3::new(centerline[i - 1].pos.x, raw_y[i - 1], centerline[i - 1].pos.z)
            } else {
                pos
            };
            let next_p = if i + 1 < n {
                Point3::new(centerline[i + 1].pos.x, raw_y[i + 1], centerline[i + 1].pos.z)
            } else {
                pos
            };

            let dx = next_p.x - prev_p.x;
            let dy = next_p.y - prev_p.y;
            let dz = next_p.z - prev_p.z;
            let len = (dx * dx + dy * dy + dz * dz).sqrt();
            let dir_3d = if len > 1e-6 {
                [dx / len, dy / len, dz / len]
            } else {
                [s.tangent.x, 0.0, s.tangent.z]
            };

            let crest_curv = if i > 0 && i + 1 < n {
                let d1 = centerline[i].pos.dist(centerline[i - 1].pos).max(0.5);
                let d2 = centerline[i + 1].pos.dist(centerline[i].pos).max(0.5);
                ((raw_y[i + 1] - raw_y[i]) / d2 - (raw_y[i] - raw_y[i - 1]) / d1).abs()
                    / (0.5 * (d1 + d2))
            } else {
                0.0
            };

            let (is_bridge, is_tunnel, bridge_structure) = graph
                .edges
                .get(s.edge_idx)
                .map_or((false, false, BridgeStructure::Unspecified), |e| {
                    (
                        e.bridge || e.layer > 0,
                        e.tunnel || e.layer < 0,
                        e.bridge_structure,
                    )
                });

            let (way_id, lanes, oneway, has_explicit_width) = graph
                .edges
                .get(s.edge_idx)
                .map_or((0, 1, false, false), |e| {
                    (e.way_id, e.lanes, e.oneway, e.has_explicit_width)
                });

            out.push(Sample3D {
                pos,
                way_id,
                lanes,
                oneway,
                tangent_xz: s.tangent,
                dir_3d,
                distance_2d: s.distance_m,
                distance_3d: dist_3d,
                width_m: s.width_m,
                has_explicit_width,
                surface: s.surface,
                kind: s.kind,
                curvature: s.curvature,
                crest_curvature: crest_curv,
                bank_rad: banks[i],
                edge_lift_l: 0.0,
                edge_lift_r: 0.0,
                is_bridge,
                bridge_structure,
                is_tunnel,
                edge_idx: s.edge_idx,
            });
        }
        out
    }

    #[allow(clippy::too_many_arguments)]
    fn emit_road_corridor(
        &self,
        samples: &[Sample3D],
        closed: bool,
        is_bridge: bool,
        is_tunnel: bool,
        is_main_corridor: bool,
        sight: Option<&SightSolid>,
        terrain: &dyn TerrainSampler,
        water: Option<&WaterPlan>,
        road_grid: &RoadSpatialGrid<'_>,
        junction_nodes: &[(Point2, f64)],
        platforms: &mut [PlatformSpec],
        urban_areas: &[Vec<Point2>],
        give_ways: &[(Point2, Option<usize>)],
        terrain_uv: [f64; 4],
        chunk_map: &mut BTreeMap<(i32, i32), Vec<MeshData>>,
        tag: &str,
        town: Option<&TownMask>,
    ) {
        if samples.len() < 2 {
            return;
        }
        let anchor = samples[0].pos.xz();
        // La calzada se emite por tramos de una sola superficie: una pista de rally que empieza
        // en un camino de grava y sigue por una carretera asfaltada no puede llevar un único
        // material para todo el recorrido.
        struct RoadRun {
            surface: RoadSurfaceType,
            material: MeshMaterial,
            mesh: MeshData,
        }
        let mut road_runs: Vec<RoadRun> = Vec::new();
        let mut road_run_counts: HashMap<RoadSurfaceType, usize> = HashMap::new();
        let mut markings_mesh = MeshData::new(
            format!("markings_{tag}"),
            "markings",
            SurfaceKind::Road,
            MeshMaterial::Markings,
            false,
        );
        // Tyre tracks go in their own mesh with their own material: they are gear blended over
        // the asphalt, not paint, so they must never be drawn with the marking atlas or clipped
        // to the paint rules. The name has no digit-and-surface prefix on purpose: AC reads any
        // `1ROAD_`/`1WALL_` name as a collision surface, and a band sitting 1.5 cm over the road
        // must stay paint, never something the wheels touch.
        let mut wear_mesh = MeshData::new(
            format!("wear_{tag}"),
            "wear",
            SurfaceKind::Road,
            MeshMaterial::Wear,
            false,
        );
        // Decals of the surface (repairs, seals, manholes, the crumbled edge, the oil of the lane)
        // share one atlas and one material, so the whole route is one more draw call. Like the
        // paint they carry no digit-and-surface prefix: they are gear laid a few millimetres over
        // the road, never something the wheels touch.
        let mut decal_mesh = MeshData::new(
            format!("decals_{tag}"),
            "decals",
            SurfaceKind::Road,
            MeshMaterial::Decal,
            false,
        );
        let mut give_way_mesh = MeshData::new(
            format!("markings_give_way_{tag}"),
            "markings",
            SurfaceKind::Road,
            MeshMaterial::Markings,
            false,
        );
        // The beam is drawn and the car hits something else: a solid, smooth block behind its
        // crest. A W sheet as the collider let a side hit at speed tunnel through it and drop
        // the car under the world, and its folds caught the car instead of letting it slide.
        let mut guardrail_left = MeshData::new(
            format!("guardrail_l_{tag}"),
            "galvanised",
            SurfaceKind::Wall,
            MeshMaterial::Galvanised,
            false,
        );
        let mut guardrail_right = MeshData::new(
            format!("guardrail_r_{tag}"),
            "galvanised",
            SurfaceKind::Wall,
            MeshMaterial::Galvanised,
            false,
        );
        let mut guardrail_col_left = MeshData::new(
            format!("1WALL_guardrail_l_{tag}"),
            MeshData::COLLISION_MATERIAL,
            SurfaceKind::Wall,
            MeshMaterial::Wall,
            true,
        );
        let mut guardrail_col_right = MeshData::new(
            format!("1WALL_guardrail_r_{tag}"),
            MeshData::COLLISION_MATERIAL,
            SurfaceKind::Wall,
            MeshMaterial::Wall,
            true,
        );
        let mut guardrail_posts = MeshData::new(
            format!("guardrail_posts_{tag}"),
            "galvanised",
            SurfaceKind::Wall,
            MeshMaterial::Galvanised,
            false,
        );
        // The stone parapet of an unpaved track: the cheap containment of a dirt road that falls
        // away. It is built like the beam, visual wall plus its own solid block, because the wall
        // the driver sees and the surface the car hits are not the same mesh either.
        let mut parapet_left = MeshData::new(
            format!("parapet_l_{tag}"),
            "stone_rubble",
            SurfaceKind::Wall,
            MeshMaterial::StoneRubble,
            false,
        );
        let mut parapet_right = MeshData::new(
            format!("parapet_r_{tag}"),
            "stone_rubble",
            SurfaceKind::Wall,
            MeshMaterial::StoneRubble,
            false,
        );
        let mut parapet_col_left = MeshData::new(
            format!("1WALL_parapet_l_{tag}"),
            MeshData::COLLISION_MATERIAL,
            SurfaceKind::Wall,
            MeshMaterial::StoneRubble,
            true,
        );
        let mut parapet_col_right = MeshData::new(
            format!("1WALL_parapet_r_{tag}"),
            MeshData::COLLISION_MATERIAL,
            SurfaceKind::Wall,
            MeshMaterial::StoneRubble,
            true,
        );
        let mut shoulder_left = MeshData::new(
            format!("1GRAVEL_shoulder_l_{tag}"),
            "gravel_shoulder",
            SurfaceKind::Gravel,
            MeshMaterial::Shoulder,
            true,
        );
        let mut shoulder_right = MeshData::new(
            format!("1GRAVEL_shoulder_r_{tag}"),
            "gravel_shoulder",
            SurfaceKind::Gravel,
            MeshMaterial::Shoulder,
            true,
        );
        let mut bridge_deck = MeshData::new(
            format!("1WALL_bridge_deck_{tag}"),
            "wall_concrete",
            SurfaceKind::Wall,
            MeshMaterial::Concrete,
            false,
        );
        let mut town_edges = TownEdges::new(&tag);
        let mut bridge_piers = MeshData::new(
            format!("1WALL_bridge_piers_{tag}"),
            "wall_concrete",
            SurfaceKind::Wall,
            MeshMaterial::Concrete,
            true,
        );
        // Pretiles y estribos: el tablero necesita un borde que el coche no atraviese y un
        // apoyo macizo en cada extremo, no una losa flotando sobre el cauce.
        let mut bridge_parapet_l = MeshData::new(
            format!("1WALL_bridge_parapet_l_{tag}"),
            "wall_concrete",
            SurfaceKind::Wall,
            MeshMaterial::Concrete,
            true,
        );
        let mut bridge_parapet_r = MeshData::new(
            format!("1WALL_bridge_parapet_r_{tag}"),
            "wall_concrete",
            SurfaceKind::Wall,
            MeshMaterial::Concrete,
            true,
        );
        let mut bridge_abutment = MeshData::new(
            format!("1WALL_bridge_abutment_{tag}"),
            "wall_concrete",
            SurfaceKind::Wall,
            MeshMaterial::Concrete,
            true,
        );
        // La fábrica de sillería de un puente viejo: las dos caras de los muros de
        // acompañamiento con sus arcos, y las bóvedas que los cierran por debajo. Van en mallas
        // propias para que su material sea piedra y no hormigón, y ninguna lleva prefijo de
        // superficie de colisión con dígito: los muros son decoración, la colisión es la del
        // pretil y la del tablero.
        let mut bridge_stone_l = MeshData::new(
            format!("1WALL_bridge_stone_l_{tag}"),
            "stone",
            SurfaceKind::Wall,
            MeshMaterial::Stone,
            true,
        );
        let mut bridge_stone_r = MeshData::new(
            format!("1WALL_bridge_stone_r_{tag}"),
            "stone",
            SurfaceKind::Wall,
            MeshMaterial::Stone,
            true,
        );
        let mut bridge_stone_vault = MeshData::new(
            format!("1WALL_bridge_stone_vault_{tag}"),
            "stone",
            SurfaceKind::Wall,
            MeshMaterial::Stone,
            false,
        );
        // Los hitos de arista son postes blancos, no pintura: con el material de las marcas
        // salían negros (el atlas de pintura es transparente fuera de su banda).
        let mut delineator_posts = MeshData::new(
            format!("POST_delineator_{tag}"),
            "delineator_post",
            SurfaceKind::Wall,
            MeshMaterial::DelineatorPost,
            false,
        );

        if closed {
            // Closed loop already appends the wrap-around closing sample in build_centerline.
            debug_assert!(samples.len() >= 2);
        }
        let shoulder_tile = MeshMaterial::Shoulder.uv_tile_m();
        let seg_count = samples.len() - 1;
        let seg_is_bridge: Vec<bool> = (0..seg_count)
            .map(|i| {
                let a = &samples[i];
                let b = &samples[i + 1];
                let seg_tunnel = is_tunnel || a.is_tunnel || b.is_tunnel;
                !seg_tunnel && (is_bridge || a.is_bridge)
            })
            .collect();
        // Contiguous bridge span start/end indices and 2D distances along the bridge span so
        // abutments and piers always reference the span itself rather than the full stage.
        let mut bridge_span_kind: Vec<Option<BridgeKind>> = vec![None; seg_count];
        let mut bridge_span_bounds: Vec<Option<(usize, usize)>> = vec![None; seg_count];
        let mut span_idx = 0usize;
        while span_idx < seg_count {
            if !seg_is_bridge[span_idx] {
                span_idx += 1;
                continue;
            }
            let start = span_idx;
            while span_idx + 1 < seg_count && seg_is_bridge[span_idx + 1] {
                span_idx += 1;
            }
            let end = span_idx;
            for slot in &mut bridge_span_bounds[start..=end] {
                *slot = Some((start, end));
            }
            span_idx += 1;
        }
        let mut last_pier_s = -100.0_f64;
        // One post per side and its own countdown: the spacing comes from the radius of the bend,
        // so the two margins do not step together.
        let mut next_delin_s = [14.0_f64; 2];
        let mut last_zebra_s = -40.0_f64;
        let mut delineators = DelineatorReport::default();
        // Curvature read off three stations in a row carries noise into every decision: the mean of
        // five keeps the real bend and drops the lone spike. The bionda and the posts both use it.
        let smoothed_curvature: Vec<f64> = (0..samples.len())
            .map(|i| {
                let lo = i.saturating_sub(2);
                let hi = (i + 2).min(samples.len() - 1);
                let window = &samples[lo..=hi];
                window.iter().map(|s| s.curvature).sum::<f64>() / window.len() as f64
            })
            .collect();
        // Una bionda no se decide sección a sección mirando solo la caída: también protege el
        // exterior de una curva cerrada, el borde de un cauce y el desnivel entre dos calzadas
        // paralelas. Se marca primero qué tramos la piden; la malla se emite después del bucle,
        // como tramos completos, porque los extremos bajan al suelo en rampa y eso necesita saber
        // dónde empieza y acaba cada tramo.
        //
        // The unpaved track does not take a bionda: it takes the stone parapet of its edge, decided
        // apart because it is not asked for the same things (see `parapet_wanted_on_side`). The two
        // sets of flags never overlap on a station: a bionda is never laid beside a track and a
        // parapet is never laid beside a paved road.
        let mut bionda_need: [Vec<bool>; 2] = [vec![false; seg_count], vec![false; seg_count]];
        let mut parapet_need: [Vec<bool>; 2] = [vec![false; seg_count], vec![false; seg_count]];
        let mut bionda_time = Duration::ZERO;
        if !is_tunnel {
            let t_decide = Instant::now();
            let drop_threshold = self.config.guardrail_drop_threshold_m;
            for i in 0..seg_count {
                if seg_is_bridge[i] || samples[i].is_bridge || samples[i].is_tunnel {
                    continue;
                }
                for (slot, side) in [-1.0_f64, 1.0_f64].into_iter().enumerate() {
                    // A track or an unpaved way takes no beam: a dirt road has no equipment
                    // of its own, whatever falls beside it.
                    let track = samples[i].kind == HighwayKind::Track;
                    if (track && !self.config.track_parapets)
                        || (!track && samples[i].surface.is_unpaved())
                    {
                        continue;
                    }
                    if track {
                        parapet_need[slot][i] = parapet_wanted_on_side(
                            &samples[i],
                            side,
                            drop_threshold,
                            terrain,
                            road_grid,
                            &self.config.verge,
                            junction_nodes,
                            platforms,
                            urban_areas,
                        );
                        continue;
                    }
                    bionda_need[slot][i] = bionda_wanted_on_side(
                        &samples[i],
                        smoothed_curvature[i],
                        side,
                        drop_threshold,
                        terrain,
                        water,
                        road_grid,
                        &self.config.verge,
                        junction_nodes,
                        platforms,
                        urban_areas,
                    );
                }
            }
            bionda_time += t_decide.elapsed();
        }
        // OC 35/2014 §6.1.4: two systems less than 50 m apart are joined into one continuous run.
        // Without this a two-metre knoll in the middle of the embankment splits the barrier and
        // leaves a hole right where the ground drops again. The join only bridges the ground: it
        // never fills over a junction mouth, an access, a platform or a bridge, because a barrier
        // there would cut the way in or hang off the deck.
        if !is_tunnel {
            for (slot, side) in [-1.0_f64, 1.0_f64].into_iter().enumerate() {
                for barrier in [BarrierKind::Bionda, BarrierKind::Parapet] {
                    let need = match barrier {
                        BarrierKind::Bionda => &mut bionda_need[slot],
                        BarrierKind::Parapet => &mut parapet_need[slot],
                    };
                    join_barrier_runs(
                        need,
                        samples,
                        &seg_is_bridge,
                        side,
                        barrier,
                        road_grid,
                        junction_nodes,
                        platforms,
                        urban_areas,
                    );
                }
            }
        }
        // The edge posts are bolted to the beam where a barrier runs (OC 309/90 §4.3), so a run
        // takes the posts of its whole length out. A stub does not: the drop of a shelf road
        // flickers around the three metres of the OC 35/2014, and a run of four metres among
        // hundreds of them is not a barrier that a driver reads as the edge of the road. Left as
        // it is, a stretch whose drop flickers loses its posts for kilometres and the export shows
        // neither a beam nor a post, which is the hole the audit denounces as a gap of kilometres.
        let mut bionda_edge: [Vec<bool>; 2] = [vec![false; seg_count], vec![false; seg_count]];
        for (slot, need) in bionda_need.iter().enumerate() {
            let along = |index: usize| samples.get(index).map_or(0.0, |s| s.distance_2d);
            bionda_edge[slot] = barrier_marks_edge(need, along, DELINEATOR_BARRIER_MIN_RUN_M);
        }
        let (mut cur_al, mut cur_ar, _) = road_edge_positions(&samples[0]);
        // Las tres razones por las que la línea central es continua, por separado porque no pesan
        // lo mismo: el mapa (`overtaking=no`) y un cruce cerca son peligros que se pintan aunque
        // el conductor vea, mientras que la curvatura es la regla antigua y solo decide donde la
        // visibilidad no encuentra nada delante.
        let sample_tags: Vec<RoadStreetTags> = samples
            .iter()
            .map(|s| self.street.road_tags(s.way_id))
            .collect();
        let blind_curvature = self.config.blind_curve_curvature;
        let tagged_solid: Vec<bool> = sample_tags
            .iter()
            .map(|tags| tags.overtaking == Some(false))
            .collect();
        let crossing_solid: Vec<bool> = samples
            .iter()
            .map(|s| {
                nearest_junction_dist(s.pos.xz(), junction_nodes)
                    .is_some_and(|(_, d)| d <= CROSSING_APPROACH_M)
            })
            .collect();
        let blind_solid: Vec<bool> = samples
            .iter()
            .map(|s| s.curvature.abs() >= blind_curvature || s.crest_curvature >= 0.008)
            .collect();
        // La continua que llega se anuncia igual venga de la visibilidad o de la curvatura: el
        // preaviso (M-1.9) mira las dos.
        let solid_ahead: Vec<bool> = (0..samples.len())
            .map(|i| {
                tagged_solid[i]
                    || crossing_solid[i]
                    || blind_solid[i]
                    || sight.is_some_and(|sight| {
                        sight.forward.get(i).copied().unwrap_or(false)
                            || sight.backward.get(i).copied().unwrap_or(false)
                    })
            })
            .collect();
        let mut mark_frames: Vec<SegMarkFrame> = Vec::new();

        for i in 0..seg_count {
            let a = &samples[i];
            let b = &samples[i + 1];
            let (_, _, an) = road_edge_positions(a);
            let (raw_bl, raw_br, bn) = road_edge_positions(b);
            let al = cur_al;
            let ar = cur_ar;
            let prog_l = (raw_bl.x - al.x) * a.tangent_xz.x + (raw_bl.z - al.z) * a.tangent_xz.z;
            let bl = if prog_l < 0.05 { al } else { raw_bl };
            let prog_r = (raw_br.x - ar.x) * a.tangent_xz.x + (raw_br.z - ar.z) * a.tangent_xz.z;
            let br = if prog_r < 0.05 { ar } else { raw_br };
            cur_al = bl;
            cur_ar = br;

            let ra = a.tangent_xz.perp();
            let rb = b.tangent_xz.perp();

            let road_material = road_surface_material(a.surface, a.kind);
            if road_runs
                .last()
                .is_none_or(|run| run.surface != a.surface || run.material != road_material)
            {
                let count = road_run_counts.entry(a.surface).or_insert(0);
                *count += 1;
                let prefix = a.surface.to_surface_kind().ac_prefix();
                let name = if *count == 1 {
                    format!("{prefix}_{tag}")
                } else {
                    format!("{prefix}_{tag}_{count}")
                };
                let mat_tag = match a.surface {
                    RoadSurfaceType::Asphalt => "asphalt",
                    RoadSurfaceType::Dirt => "dirt",
                    RoadSurfaceType::Gravel => "gravel",
                    RoadSurfaceType::Sand => "sand",
                    RoadSurfaceType::Cobblestone => "cobblestone",
                };
                road_runs.push(RoadRun {
                    surface: a.surface,
                    material: road_material,
                    mesh: MeshData::new(
                        name,
                        mat_tag,
                        a.surface.to_surface_kind(),
                        road_material,
                        true,
                    ),
                });
            }
            let road_mesh = &mut road_runs.last_mut().unwrap().mesh;
            let uv_tile = road_material.uv_tile_m();
            let width_uv = (a.width_m / uv_tile).max(0.01);

            let va = (a.distance_3d as f32) / uv_tile;
            let vb = (b.distance_3d as f32) / uv_tile;
            let va_sh = (a.distance_3d as f32) / shoulder_tile;
            let vb_sh = (b.distance_3d as f32) / shoulder_tile;

            let seg_tunnel = is_tunnel || a.is_tunnel || b.is_tunnel;
            let seg_bridge = seg_is_bridge[i];
            // La clase de puente de este tramo: la etiqueta del camino manda, y sin ella decide el
            // vano y la clase de vía. Se calcula una vez por tramo porque el pretil y la fábrica
            // tienen que coincidir: un puente no lleva pretil de piedra y losa de hormigón.
            let seg_bridge_kind = seg_bridge.then(|| {
                let (span_start, span_end) = bridge_span_bounds[i].unwrap_or((i, i));
                let span_m = (samples[span_end + 1].distance_2d
                    - samples[span_start].distance_2d)
                    .max(0.0);
                BridgeKind::classify(
                    a.bridge_structure,
                    span_m,
                    a.kind,
                    point_is_urban(a.pos.xz(), urban_areas),
                )
            });
            let an_mid_l = surface_normal(a, -0.5 * a.width_m as f64);
            let an_mid_r = surface_normal(a, 0.5 * a.width_m as f64);
            let bn_mid_l = surface_normal(b, -0.5 * b.width_m as f64);
            let bn_mid_r = surface_normal(b, 0.5 * b.width_m as f64);
            let clip_surface = !seg_bridge && !seg_tunnel && !platforms.is_empty();
            push_road_quad_clipped(
                road_mesh,
                Vertex { pos: al.to_f32_array(), normal: an_mid_l, uv: [0.0, va] },
                Vertex { pos: a.pos.to_f32_array(), normal: an_mid_l, uv: [0.5 * width_uv, va] },
                Vertex { pos: b.pos.to_f32_array(), normal: bn_mid_l, uv: [0.5 * width_uv, vb] },
                Vertex { pos: bl.to_f32_array(), normal: bn_mid_l, uv: [0.0, vb] },
                clip_surface,
                is_main_corridor,
                road_material,
                platforms,
            );
            push_road_quad_clipped(
                road_mesh,
                Vertex { pos: a.pos.to_f32_array(), normal: an_mid_r, uv: [0.5 * width_uv, va] },
                Vertex { pos: ar.to_f32_array(), normal: an_mid_r, uv: [width_uv, va] },
                Vertex { pos: br.to_f32_array(), normal: bn_mid_r, uv: [width_uv, vb] },
                Vertex { pos: b.pos.to_f32_array(), normal: bn_mid_r, uv: [0.5 * width_uv, vb] },
                clip_surface,
                is_main_corridor,
                road_material,
                platforms,
            );

            let mid_x = 0.5 * (a.pos.x + b.pos.x);
            let mid_z = 0.5 * (a.pos.z + b.pos.z);
            let mid_y = 0.5 * (a.pos.y + b.pos.y);
            let seg_mid = Point2::new(mid_x, mid_z);

            // Narrow rural gravel shoulders only on open roads (suppressed at junctions & parallel roads)
            if !a.kind.is_urban()
                && !seg_bridge
                && !seg_tunnel
                && a.kind != HighwayKind::Footway
            {
                let sh_w = 0.85;
                let sh_drop = 0.08;
                let sh_u = (sh_w / shoulder_tile as f64) as f32;
                let mid_l = Point2::new(0.5 * (al.x + bl.x), 0.5 * (al.z + bl.z));
                let mid_r = Point2::new(0.5 * (ar.x + br.x), 0.5 * (ar.z + br.z));

                if !near_junction(mid_l, junction_nodes, 0.75, 2.0)
                    && !near_other_road(mid_l, a.edge_idx, road_grid, 0.5)
                    && !point_in_any_platform(mid_l, platforms, 0.25)
                {
                    let asl = Point3::new(al.x - ra.x * sh_w, al.y - sh_drop, al.z - ra.z * sh_w);
                    let bsl = Point3::new(bl.x - rb.x * sh_w, bl.y - sh_drop, bl.z - rb.z * sh_w);
                    push_quad_clipped_outside(
                        &mut shoulder_left,
                        Vertex { pos: asl.to_f32_array(), normal: an, uv: [0.0, va_sh] },
                        Vertex { pos: al.to_f32_array(), normal: an, uv: [sh_u, va_sh] },
                        Vertex { pos: bl.to_f32_array(), normal: bn, uv: [sh_u, vb_sh] },
                        Vertex { pos: bsl.to_f32_array(), normal: bn, uv: [0.0, vb_sh] },
                        platforms,
                    );
                }

                if !near_junction(mid_r, junction_nodes, 0.75, 2.0)
                    && !near_other_road(mid_r, a.edge_idx, road_grid, 0.5)
                    && !point_in_any_platform(mid_r, platforms, 0.25)
                {
                    let asr = Point3::new(ar.x + ra.x * sh_w, ar.y - sh_drop, ar.z + ra.z * sh_w);
                    let bsr = Point3::new(br.x + rb.x * sh_w, br.y - sh_drop, br.z + rb.z * sh_w);
                    push_quad_clipped_outside(
                        &mut shoulder_right,
                        Vertex { pos: ar.to_f32_array(), normal: an, uv: [0.0, va_sh] },
                        Vertex { pos: asr.to_f32_array(), normal: an, uv: [sh_u, va_sh] },
                        Vertex { pos: bsr.to_f32_array(), normal: bn, uv: [sh_u, vb_sh] },
                        Vertex { pos: br.to_f32_array(), normal: bn, uv: [0.0, vb_sh] },
                        platforms,
                    );
                }
            }

            // Road center markings, continuous white edge lines, zebra crossings & stop lines
            let street_tags = self.street.road_tags(a.way_id);

            // Tyre tracks go down on every asphalt segment, whatever the paint decides: a
            // `lane_markings=no` road still shows where the tyres roll. They are not paint, so
            // they stay out of the block below, and they skip the junction mouths and the
            // platform overlaps where the traffic spreads over the whole width.
            if a.surface == RoadSurfaceType::Asphalt
                && !(!is_main_corridor && point_in_any_platform(seg_mid, platforms, 0.2))
                && (is_main_corridor || !near_junction(seg_mid, junction_nodes, 0.85, 6.0))
            {
                let track_lanes = if a.lanes >= 2 {
                    a.lanes as usize
                } else if a.oneway || a.width_m >= 5.5 {
                    2
                } else {
                    1
                };
                let lane_w = a.width_m as f64 / track_lanes as f64;
                let track_ua = (a.distance_3d / MARKING_UV_TILE_M) as f32;
                let track_ub = (b.distance_3d / MARKING_UV_TILE_M) as f32;
                for k in 0..track_lanes {
                    let lane_centre = (k as f64 + 0.5 - 0.5 * track_lanes as f64) * lane_w;
                    push_tyre_tracks(
                        &mut wear_mesh,
                        a,
                        b,
                        an,
                        bn,
                        lane_centre,
                        track_ua,
                        track_ub,
                    );
                }
            }

            // Decals of the surface: the repairs, the tar snakes, the covers and the crumbled
            // edge of every asphalt stretch that is not a junction mouth, a platform or a deck.
            // The paint of a junction already says what the surface there is, and a repair patch
            // across a stop line is the one thing a driver would notice as fake.
            if a.surface == RoadSurfaceType::Asphalt && !seg_tunnel && !seg_bridge {
                let blocked = point_in_any_platform(seg_mid, platforms, 0.2)
                    || near_junction(seg_mid, junction_nodes, 0.85, 8.0);
                let segment = decals::DecalSegment {
                    s_m: a.distance_3d,
                    len_m: (b.distance_3d - a.distance_3d).max(0.0),
                    half_width_m: f64::from(a.width_m) * 0.5,
                    lanes: a.lanes,
                    oneway: a.oneway,
                    kind: a.kind,
                    urban: point_is_urban(seg_mid, urban_areas),
                    seed: decal_seed(a.way_id),
                    blocked,
                };
                for decal in decals::plan_segment(&segment) {
                    push_decal(&mut decal_mesh, a, b, ra, rb, an, bn, &decal);
                }
            }

            if a.surface == RoadSurfaceType::Asphalt && street_tags.lane_markings != Some(false) {
                let mid_l = Point2::new(0.5 * (al.x + bl.x), 0.5 * (al.z + bl.z));
                let mid_r = Point2::new(0.5 * (ar.x + br.x), 0.5 * (ar.z + br.z));
                let own_class = road_class(a.kind);
                let own_hw = a.width_m as f64 * 0.5;
                let is_roundabout = street_tags.roundabout;
                let branch_in_platform =
                    !is_main_corridor && point_in_any_platform(seg_mid, platforms, 0.2);

                // 1) Lane separators and centre line (Norma 8.2-IC / BOE-A-2025-12199)
                let urban = point_is_urban(seg_mid, urban_areas);
                // The aerial photo can withdraw a centre line it does not show. A stretch the
                // detector measured as unpainted also swallows the segments it only partly covers,
                // so the line stops where the photo says and not half a dash later. Only in corridor
                // mode, where a sample's distance is the route's own; edge lines are never touched.
                let photo_removes_centre = is_main_corridor
                    && self.centre_line_absent.iter().any(|&(s0, s1)| {
                        let seg_end = b.distance_2d;
                        a.distance_2d < s1 + 1.0 && seg_end > s0 - 1.0
                    });
                let tagged_lanes = usize::from(street_tags.lanes.unwrap_or_else(|| {
                    street_tags.lanes_forward.unwrap_or(0)
                        + street_tags.lanes_backward.unwrap_or(0)
                }));
                let explicit_single_lane = street_tags.lanes == Some(1);
                let high_class = matches!(a.kind, HighwayKind::Motorway | HighwayKind::Primary);
                let real_wide_centre = a.has_explicit_width && a.width_m >= 6.0;
                // `lanes=2` on a local road says that two cars pass each other, not that there is
                // paint between them: under 6 m of carriageway the norm paints only the edges.
                // Such a road needs a measured width, a marking tag or the photograph.
                let minor_road = matches!(
                    a.kind,
                    HighwayKind::Tertiary
                        | HighwayKind::Unclassified
                        | HighwayKind::Residential
                        | HighwayKind::Track
                );
                // Paint the aerial photo shows on this road, when the tags say nothing about it.
                // An explicit `marking:centre=*` is the map's own word on the paint and wins over
                // the photograph, so the photo only fills the silence the tags leave.
                let photo_paint = street_tags
                    .photo_paint
                    .filter(|_| street_tags.centre_line.is_none());
                // A photographed centre line makes the road two-lane for painting purposes, which
                // is what lets an untagged country road carry the line its photo shows.
                let photo_centre = photo_paint.and_then(|p| p.centre);
                let photo_adds_line = photo_centre.is_some_and(|c| c != CentreLine::None);
                let lanes = if a.lanes >= 2 {
                    a.lanes as usize
                } else if photo_adds_line {
                    2
                } else if !a.oneway
                    && !explicit_single_lane
                    && ((high_class && a.width_m >= 5.5)
                        || (a.kind == HighwayKind::Secondary && real_wide_centre))
                {
                    2
                } else {
                    1
                };
                let centre_allowed = !explicit_single_lane
                    && !photo_removes_centre
                    && lanes >= 2
                    // A narrow road carries no centre line, except when the map or the photograph
                    // says the paint is there: the evidence wins over the width rule.
                    && (a.width_m >= 5.5
                        || street_tags.centre_line.is_some()
                        || photo_adds_line)
                    && (tagged_lanes >= if minor_road { 3 } else { 2 }
                        || high_class
                        || (!matches!(
                            a.kind,
                            HighwayKind::Residential
                                | HighwayKind::Unclassified
                                | HighwayKind::Track
                                | HighwayKind::Footway
                        ) && real_wide_centre)
                        || street_tags.centre_line.is_some()
                        || street_tags.lane_markings == Some(true)
                        || photo_adds_line);
                let class = mark_class(a.kind, urban, a.oneway);
                let centre_unmasked = centre_allowed
                    && !branch_in_platform
                    && !overlapped_by_priority_asphalt(
                        seg_mid,
                        a.tangent_xz,
                        a.edge_idx,
                        own_class,
                        own_hw,
                        is_main_corridor,
                        road_grid,
                        junction_nodes,
                        0.3,
                    )
                    && (is_main_corridor
                        || is_roundabout
                        || keeps_markings_at_junction(
                            nearest_junction_dist(seg_mid, junction_nodes)
                                .map_or(seg_mid, |(jp, _)| jp),
                            a.tangent_xz,
                            road_grid,
                        )
                        || (!near_junction(seg_mid, junction_nodes, 0.85, 4.5)
                            && !near_crossing_road(
                                seg_mid,
                                a.pos.xz(),
                                b.pos.xz(),
                                a.tangent_xz,
                                a.edge_idx,
                                road_grid,
                                junction_nodes,
                                0.3,
                            )));
                let centre_kind = if centre_unmasked {
                    match street_tags.centre_line {
                        Some(CentreLine::None) => None,
                        Some(CentreLine::Dashed) => Some(CentreKind::Dashed),
                        Some(CentreLine::Solid) => Some(CentreKind::Solid),
                        Some(CentreLine::Double) => Some(CentreKind::Double),
                        Some(CentreLine::OvertakingOneSide { solid_left }) => {
                            Some(CentreKind::OvertakingOneSide { solid_left })
                        }
                        // The directional `overtaking:forward`/`overtaking:backward` tags are the
                        // next authority: when they disagree they name a one-sided overtaking zone,
                        // which wins over both the photograph and the geometry rule.
                        None if let Some(kind) = overtaking_tags_kind(street_tags) => Some(kind),
                        // The photo is the next authority after the tags: a stretch the map
                        // leaves untagged keeps the pattern the aerial photograph shows, dashed
                        // or continuous, instead of the rule's guess from the road class.
                        None if photo_centre.is_some_and(|c| c != CentreLine::None) => {
                            match photo_centre {
                                Some(CentreLine::Solid) => Some(CentreKind::Solid),
                                Some(CentreLine::Double) => Some(CentreKind::Double),
                                Some(CentreLine::OvertakingOneSide { solid_left }) => {
                                    Some(CentreKind::OvertakingOneSide { solid_left })
                                }
                                _ => Some(CentreKind::Dashed),
                            }
                        }
                        // `overtaking=no` es la palabra del mapa sobre toda la vía: vale para los
                        // dos sentidos y ninguna otra regla la discute.
                        None if tagged_solid[i] || tagged_solid[i + 1] => {
                            if lanes >= 4 {
                                Some(CentreKind::Double)
                            } else {
                                Some(CentreKind::Solid)
                            }
                        }
                        // La aproximación a un cruce prohíbe adelantar porque el cruce es un
                        // peligro, no porque no se vea: se pinta aunque la visual sea larga.
                        None if crossing_solid[i] || crossing_solid[i + 1] => {
                            Some(CentreKind::Solid)
                        }
                        // La visibilidad medida es la que decide después de las etiquetas y la
                        // foto: la norma prohíbe adelantar por lo que el conductor ve, no por el
                        // radio de la curva (Norma 3.1-IC, tablas 3.2 y 3.3). Solo cuando la
                        // visibilidad no encuentra nada delante queda la regla de curvatura.
                        None if let Some(kind) = sight_centre_kind(sight, i, is_roundabout) => {
                            Some(kind)
                        }
                        None if blind_solid[i] || blind_solid[i + 1] => Some(CentreKind::Solid),
                        None if solid_within(&solid_ahead, samples, i, PREAVISO_AHEAD_M) => {
                            Some(CentreKind::Preaviso)
                        }
                        None => Some(CentreKind::Dashed),
                    }
                } else {
                    None
                };

                // 2) White edge lines (M-2.6): continuous along open road, interrupted with
                //    dashes at side-road mouths on the main road and on roundabout rings; never
                //    on a side with a (facade-fitted) sidewalk.
                let [sw_l, sw_r] =
                    self.street
                        .sidewalk_widths_for_edge(a.edge_idx, a.way_id, a.kind, urban);
                let (walk_l, walk_r) = (sw_l > 0.0, sw_r > 0.0);
                let has_shoulder_l = !urban && !a.kind.is_urban() && !walk_l;
                let has_shoulder_r = !urban && !a.kind.is_urban() && !walk_r;
                let has_shoulder_centre = has_shoulder_l || has_shoulder_r;
                let centre_line_w = line_width_for(class, a.width_m, has_shoulder_centre);
                let edge_l_w = line_width_for(class, a.width_m, has_shoulder_l);
                let edge_r_w = line_width_for(class, a.width_m, has_shoulder_r);
                let mark_ua = (a.distance_3d / MARKING_UV_TILE_M) as f32;
                let mark_ub = (b.distance_3d / MARKING_UV_TILE_M) as f32;
                let wide_enough = street_tags.lane_markings == Some(true)
                    || (a.has_explicit_width && a.width_m >= WIDE_ROAD_M)
                    || (!urban
                        && matches!(
                            a.kind,
                            HighwayKind::Motorway | HighwayKind::Primary | HighwayKind::Raceway
                        )
                        && a.width_m >= WIDE_ROAD_M)
                    || (is_roundabout && a.width_m >= 4.0)
                    // The photo shows both edge lines on this stretch: paint them even where the
                    // width rule would have left a narrow country road unmarked.
                    || photo_paint.is_some_and(|p| p.edges);
                let edge_l_on = wide_enough && (is_roundabout || !walk_l);
                let edge_r_on = wide_enough && (is_roundabout || !walk_r);
                // The edge line runs on the lane edge, not on the edge of the asphalt: the paved
                // shoulder the road carries sits outside it. It never reaches the middle of the
                // road, whatever the shoulder of the way says.
                let shoulder_m = self
                    .street
                    .shoulder_for_edge(a.edge_idx, f64::from(a.kind.default_paved_shoulder_m()));
                let edge_inset_m =
                    EDGE_INSET_M + shoulder_m.clamp(0.0, f64::from(a.width_m) * 0.5 - 1.0);
                let classify_edge = |enabled: bool, mid_side: Point2| -> Option<EdgeMarkKind> {
                    if !enabled || branch_in_platform {
                        return None;
                    }
                    if overlapped_by_priority_asphalt(
                        mid_side,
                        a.tangent_xz,
                        a.edge_idx,
                        own_class,
                        own_hw,
                        is_main_corridor,
                        road_grid,
                        junction_nodes,
                        0.25,
                    ) {
                        return None;
                    }
                    if !is_main_corridor
                        && !is_roundabout
                        && near_junction(mid_side, junction_nodes, 0.82, 2.5)
                    {
                        return None;
                    }
                    if other_asphalt_road_at_edge(
                        mid_side,
                        a.tangent_xz,
                        a.edge_idx,
                        is_main_corridor,
                        road_grid,
                        junction_nodes,
                        0.8,
                    ) {
                        if is_main_corridor || is_roundabout {
                            Some(EdgeMarkKind::DashedMouth)
                        } else {
                            None
                        }
                    } else {
                        Some(EdgeMarkKind::Solid)
                    }
                };
                let edge_l = classify_edge(edge_l_on, mid_l);
                let edge_r = classify_edge(edge_r_on, mid_r);

                // The photo's wear map is keyed by route distance, which only the main corridor's
                // samples carry; branch edges keep their own distance and the width heuristic.
                let centre_wear = if is_main_corridor {
                    centre_wear_for(
                        a.distance_2d,
                        b.distance_2d,
                        a.width_m,
                        &self.centre_line_worn,
                    )
                } else if a.width_m < 6.5 {
                    0.4
                } else {
                    0.0
                };

                mark_frames.push(SegMarkFrame {
                    seg_idx: i,
                    al,
                    bl,
                    ar,
                    br,
                    an,
                    bn,
                    ua: mark_ua,
                    ub: mark_ub,
                    lanes,
                    oneway: a.oneway,
                    class,
                    centre_line_w,
                    edge_l_w,
                    edge_r_w,
                    centre_active: centre_unmasked,
                    centre_kind,
                    centre_wear,
                    edge_l,
                    edge_r,
                    edge_inset_m,
                });

                // 3) Heuristic zebra crossings (pasos de cebra)
                let seg_len = a.pos.xz().dist(b.pos.xz());
                if seg_len > 0.25 {
                    let is_zebra_kind =
                        matches!(a.kind, HighwayKind::Residential | HighwayKind::Tertiary);

                    let interp_pos = |t: f64| -> Point3 {
                        Point3::new(
                            a.pos.x + (b.pos.x - a.pos.x) * t,
                            a.pos.y + (b.pos.y - a.pos.y) * t,
                            a.pos.z + (b.pos.z - a.pos.z) * t,
                        )
                    };

                    // Junction-proximity zebra heuristic, only when OSM maps no crossing in this area.
                    if is_zebra_kind && a.width_m >= 5.0 && self.street.crossings.is_empty() {
                        let mut emitted_end_zebra = false;
                        if seg_len >= 12.0 {
                            for &(jp, _) in junction_nodes {
                                let da = a.pos.xz().dist(jp);
                                let db = b.pos.xz().dist(jp);
                                if da <= 1.5 && seg_len >= 11.0 {
                                    let t = (8.3 / seg_len).clamp(0.0, 1.0);
                                    let cp = interp_pos(t);
                                    if !near_other_road(cp.xz(), a.edge_idx, road_grid, 0.25)
                                        && !overlapped_by_priority_asphalt(
                                            cp.xz(),
                                            a.tangent_xz,
                                            a.edge_idx,
                                            own_class,
                                            own_hw,
                                            is_main_corridor,
                                            road_grid,
                                            junction_nodes,
                                            0.25,
                                        )
                                    {
                                        let zs = lerp_sample_3d(a, b, t);
                                        emit_zebra_stripes(
                                            &mut markings_mesh,
                                            cp,
                                            &zs,
                                            a.tangent_xz,
                                            ra,
                                            an,
                                            a.width_m,
                                            zs.distance_3d,
                                        );
                                        last_zebra_s = a.distance_2d + 8.3;
                                        emitted_end_zebra = true;
                                    }
                                }
                                if db <= 1.5 && seg_len >= 11.0 {
                                    let t = ((seg_len - 8.3) / seg_len).clamp(0.0, 1.0);
                                    let cp = interp_pos(t);
                                    if !near_other_road(cp.xz(), a.edge_idx, road_grid, 0.25)
                                        && !overlapped_by_priority_asphalt(
                                            cp.xz(),
                                            a.tangent_xz,
                                            a.edge_idx,
                                            own_class,
                                            own_hw,
                                            is_main_corridor,
                                            road_grid,
                                            junction_nodes,
                                            0.25,
                                        )
                                    {
                                        let zs = lerp_sample_3d(a, b, t);
                                        emit_zebra_stripes(
                                            &mut markings_mesh,
                                            cp,
                                            &zs,
                                            a.tangent_xz,
                                            ra,
                                            an,
                                            a.width_m,
                                            zs.distance_3d,
                                        );
                                        last_zebra_s = b.distance_2d - 8.3;
                                        emitted_end_zebra = true;
                                    }
                                }
                            }
                        }
                        if !emitted_end_zebra && a.distance_2d - last_zebra_s >= 18.0 {
                            if let Some((_, jd)) = nearest_junction_dist(seg_mid, junction_nodes) {
                                if (7.0..=9.6).contains(&jd)
                                    && !near_other_road(seg_mid, a.edge_idx, road_grid, 0.25)
                                    && !overlapped_by_priority_asphalt(
                                        seg_mid,
                                        a.tangent_xz,
                                        a.edge_idx,
                                        own_class,
                                        own_hw,
                                        is_main_corridor,
                                        road_grid,
                                        junction_nodes,
                                        0.25,
                                    )
                                {
                                    let cp = interp_pos(0.5);
                                    let zs = lerp_sample_3d(a, b, 0.5);
                                    emit_zebra_stripes(
                                        &mut markings_mesh,
                                        cp,
                                        &zs,
                                        a.tangent_xz,
                                        ra,
                                        an,
                                        a.width_m,
                                        zs.distance_3d,
                                    );
                                    last_zebra_s = a.distance_2d;
                                }
                            }
                        }
                    }
                }
            }

            // DGT White Delineator Posts (hitos de arista) on open rural/interurban roads
            if !seg_tunnel
                && !seg_bridge
                && matches!(
                    a.kind,
                    HighwayKind::Motorway
                        | HighwayKind::Primary
                        | HighwayKind::Secondary
                        | HighwayKind::Tertiary
                        | HighwayKind::Unclassified
                )
            {
                // OC 309/90 §5: the post is the hectometre counter, so its spacing comes from the
                // radius of the bend (50 m on a tangent, 10 m below 100 m). Under R = 100 m one of
                // every two is left out on the inner side of the bend, which is the side the driver
                // already has in front of him.
                let radius = if smoothed_curvature[i].abs() > 1e-6 {
                    1.0 / smoothed_curvature[i].abs()
                } else {
                    f64::INFINITY
                };
                let base_spacing = delineator_spacing_m(radius);
                let inner_is_right = smoothed_curvature[i] > 0.0;
                let urban_here = a.kind.is_urban() || point_is_urban(a.pos.xz(), urban_areas);
                // La travesía es la misma que la de las placas y la que audita el poblado: la
                // calle con bordillo, la casa que la frente y el tramo entre dos placas.
                let in_town_at = |distance: f64| match town {
                    Some(mask) => mask.is_town_at(distance),
                    None => urban_here,
                };

                for (slot, side) in [-1.0_f64, 1.0_f64].into_iter().enumerate() {
                    let inner = (side > 0.0) == inner_is_right;
                    let spacing = if inner && radius < 100.0 {
                        base_spacing * 2.0
                    } else {
                        base_spacing
                    };
                    if next_delin_s[slot] < a.distance_2d {
                        next_delin_s[slot] = a.distance_2d + spacing;
                    }
                    while next_delin_s[slot] <= b.distance_2d {
                        let span_s = (b.distance_2d - a.distance_2d).max(1e-6);
                        let t = ((next_delin_s[slot] - a.distance_2d) / span_s).clamp(0.0, 1.0);
                        let px = a.pos.x + (b.pos.x - a.pos.x) * t;
                        let pz = a.pos.z + (b.pos.z - a.pos.z) * t;
                        let tan = a.tangent_xz.lerp(b.tangent_xz, t).normalized();
                        let rgt = tan.perp();
                        let hw = (a.width_m + (b.width_m - a.width_m) * t as f32) as f64 * 0.5;
                        let offset = hw + 0.55;
                        let mark_s = lerp_sample_3d(a, b, t);

                        let post_xz =
                            Point2::new(px + rgt.x * offset * side, pz + rgt.z * offset * side);
                        // Donde va la bionda no se pone el hito: la barrera ya marca la arista.
                        let slot_barrier = if side < 0.0 { 0 } else { 1 };
                        let town_here = in_town_at(next_delin_s[slot]);
                        let placed = !bionda_edge[slot_barrier][i]
                            && !a.surface.is_unpaved()
                            && !town_here
                            && far_from_all_junctions(post_xz, post_xz, junction_nodes, 14.0)
                            // The post may not land on another road's asphalt: the margin is
                            // measured against its edge, not against its axis plus a wide pad, or
                            // the corridor would reject itself on every bend.
                            && !near_other_road(post_xz, a.edge_idx, road_grid, 0.3)
                            && !point_in_any_platform(post_xz, platforms, 1.0);
                        if placed {
                            delineators.placed += 1;
                            // La base va sobre el arcén de su lado, no sobre el plano del eje.
                            let base_y = mark_y(&mark_s, post_xz.x, post_xz.z, 0.0) - 0.10;
                            push_box(
                                &mut delineator_posts,
                                Point3::new(post_xz.x, base_y, post_xz.z),
                                tan,
                                rgt,
                                DELINEATOR_WIDTH_M as f32,
                                DELINEATOR_HEIGHT_M as f32,
                                DELINEATOR_DEPTH_M as f32,
                            );
                        } else if a.surface.is_unpaved() {
                            // A dirt track carries no posts.
                        } else if bionda_edge[slot_barrier][i] {
                            delineators.skipped_for_barrier += 1;
                        } else if town_here {
                            delineators.skipped_in_town += 1;
                        } else if !far_from_all_junctions(post_xz, post_xz, junction_nodes, 14.0) {
                            delineators.skipped_at_junction += 1;
                        } else {
                            delineators.skipped_on_other_road += 1;
                        }
                        next_delin_s[slot] += spacing;
                    }
                }
            }

            // Las biondas se emiten después del bucle, ya como tramos completos con sus extremos
            // abatidos (ver `emit_biondas`). En el puente manda el pretil de hormigón del tablero:
            // dos barandillas metálicas superpuestas en el mismo borde solo añaden ruido y
            // colisión.

            // El canto del tablero de hormigón, su losa inferior, sus pilas y sus estribos: solo
            // para el puente viga. El de sillería lleva en su lugar los muros de acompañamiento con
            // sus arcos, que se trazan al final del corredor.
            if seg_bridge && seg_bridge_kind == Some(BridgeKind::Deck) {
                let deck_depth = BRIDGE_DECK_DEPTH_M;
                let fascia_h = (deck_depth - 0.04) as f32;
                let al_bot = Point3::new(al.x, al.y - deck_depth, al.z);
                let bl_bot = Point3::new(bl.x, bl.y - deck_depth, bl.z);
                let ar_bot = Point3::new(ar.x, ar.y - deck_depth, ar.z);
                let br_bot = Point3::new(br.x, br.y - deck_depth, br.z);

                push_vertical_strip(
                    &mut bridge_deck,
                    al_bot,
                    bl_bot,
                    fascia_h,
                    [-ra.x as f32, 0.0, -ra.z as f32],
                    va,
                    vb,
                );
                push_vertical_strip(
                    &mut bridge_deck,
                    ar_bot,
                    br_bot,
                    fascia_h,
                    [ra.x as f32, 0.0, ra.z as f32],
                    va,
                    vb,
                );
                // Soffit underside
                bridge_deck.push_quad(
                    Vertex { pos: ar_bot.to_f32_array(), normal: [0.0, -1.0, 0.0], uv: [1.0, va] },
                    Vertex { pos: al_bot.to_f32_array(), normal: [0.0, -1.0, 0.0], uv: [0.0, va] },
                    Vertex { pos: bl_bot.to_f32_array(), normal: [0.0, -1.0, 0.0], uv: [0.0, vb] },
                    Vertex { pos: br_bot.to_f32_array(), normal: [0.0, -1.0, 0.0], uv: [1.0, vb] },
                );
                // Los dos cantos de cabeza del tablero, sobre los estribos: el canto del puente no
                // acaba en un hueco abierto entre la losa y el firme.
                let (span_start, span_end) = bridge_span_bounds[i].unwrap_or((i, i));
                for (emit, bottom, top, normal) in [
                    (i == span_start, [al_bot, ar_bot], [al, ar], [-ra.x, -ra.z]),
                    (i == span_end, [bl_bot, br_bot], [bl, br], [rb.x, rb.z]),
                ] {
                    if !emit {
                        continue;
                    }
                    let normal = [normal[0] as f32, 0.0, normal[1] as f32];
                    let width = deck_depth as f32;
                    bridge_deck.push_quad(
                        Vertex { pos: bottom[0].to_f32_array(), normal, uv: [0.0, 0.0] },
                        Vertex { pos: bottom[1].to_f32_array(), normal, uv: [width, 0.0] },
                        Vertex { pos: top[1].to_f32_array(), normal, uv: [width, width] },
                        Vertex { pos: top[0].to_f32_array(), normal, uv: [0.0, width] },
                    );
                }
            }

            // El estribo de cada extremo del vano, lo lleve la losa de hormigón o la fábrica de
            // sillería: la cara que cierra el terraplén bajo el borde del tablero, con las aletas
            // que retienen el relleno por los lados de la calzada. Sin él, el firme del terraplén
            // acaba sobre el cauce y el puente no apoya en nada.
            if seg_bridge {
                let (span_start, span_end) = bridge_span_bounds[i].unwrap_or((i, i));
                let stone = seg_bridge_kind == Some(BridgeKind::MasonryArch);
                for (emit, end, at, dir) in [
                    (i == span_start, a, span_start, -1.0_f64),
                    (i == span_end, b, span_end + 1, 1.0_f64),
                ] {
                    if !emit
                        || near_lower_road(end.pos.xz(), a.edge_idx, end.pos.y, road_grid, 1.5)
                    {
                        continue;
                    }
                    let mesh = if stone {
                        &mut bridge_stone_l
                    } else {
                        &mut bridge_abutment
                    };
                    // El estribo de fábrica llega hasta el firme; el de la losa, hasta su cara
                    // inferior, que el canto de cabeza del tablero cierra por arriba.
                    let top = if stone {
                        end.pos.y - 0.04
                    } else {
                        end.pos.y - BRIDGE_DECK_DEPTH_M + 0.02
                    };
                    push_bridge_abutment(
                        mesh,
                        end,
                        at,
                        dir,
                        top,
                        samples,
                        &seg_is_bridge,
                        terrain,
                        water,
                    );
                }
            }

            // El pretil de los dos tipos de puente: hormigón sobre la losa, sillería sobre los
            // arcos. Va fuera del borde del asfalto (0,04..0,36 m) y se suprime donde una vía del
            // mismo nivel se une a la arista del tablero. Con acera en el tablero el pretil va en
            // su borde exterior, no pegado a la calzada.
            if seg_bridge {
                let bridge_tags = self.street.road_tags(a.way_id);
                let bridge_urban = point_is_urban(a.pos.xz(), urban_areas);
                let (walk_l, walk_r) = sidewalk_sides(&bridge_tags, a.kind, bridge_urban);
                let walk_off_l = if walk_l {
                    sidewalk_width_for(&bridge_tags, a.kind, true)
                } else {
                    0.0
                };
                let walk_off_r = if walk_r {
                    sidewalk_width_for(&bridge_tags, a.kind, false)
                } else {
                    0.0
                };
                let walk_h = if walk_l || walk_r { SIDEWALK_CURB_H } else { 0.0 };
                let al_p = Point3::new(
                    al.x - ra.x * walk_off_l,
                    al.y + walk_h,
                    al.z - ra.z * walk_off_l,
                );
                let bl_p = Point3::new(
                    bl.x - rb.x * walk_off_l,
                    bl.y + walk_h,
                    bl.z - rb.z * walk_off_l,
                );
                let ar_p = Point3::new(
                    ar.x + ra.x * walk_off_r,
                    ar.y + walk_h,
                    ar.z + ra.z * walk_off_r,
                );
                let br_p = Point3::new(
                    br.x + rb.x * walk_off_r,
                    br.y + walk_h,
                    br.z + rb.z * walk_off_r,
                );
                let mid_l_out = Point2::new(
                    0.5 * (al_p.x + bl_p.x) - 0.2 * (ra.x + rb.x) * 0.5,
                    0.5 * (al_p.z + bl_p.z) - 0.2 * (ra.z + rb.z) * 0.5,
                );
                let mid_r_out = Point2::new(
                    0.5 * (ar_p.x + br_p.x) + 0.2 * (ra.x + rb.x) * 0.5,
                    0.5 * (ar_p.z + br_p.z) + 0.2 * (ra.z + rb.z) * 0.5,
                );
                bridge_span_kind[i] = seg_bridge_kind;
                // El pretil de un puente de sillería es el remate de sus muros: va en la malla de
                // piedra de ese lado, que ya es de colisión, y no en la del hormigón.
                let masonry = seg_bridge_kind == Some(BridgeKind::MasonryArch);
                if !near_same_level_road(mid_l_out, a.edge_idx, mid_y, road_grid, 0.35) {
                    let (out_a, out_b) = (Point2::new(-ra.x, -ra.z), Point2::new(-rb.x, -rb.z));
                    if bridge_urban && !masonry {
                        let edge = DeckEdge { a: al, b: bl, out_a, out_b, s: [a.distance_2d, b.distance_2d] };
                        town_edges.push(&edge, walk_off_l, SIDEWALK_CURB_H, BRIDGE_DECK_DEPTH_M);
                    } else if masonry {
                        push_masonry_parapet_segment(
                            &mut bridge_stone_l,
                            al_p,
                            bl_p,
                            out_a,
                            out_b,
                            [va, vb],
                        );
                    } else {
                        push_parapet_segment(
                            &mut bridge_parapet_l,
                            al_p,
                            bl_p,
                            out_a,
                            out_b,
                            [va, vb],
                        );
                    }
                }
                if !near_same_level_road(mid_r_out, a.edge_idx, mid_y, road_grid, 0.35) {
                    if bridge_urban && !masonry {
                        let edge = DeckEdge { a: ar, b: br, out_a: ra, out_b: rb, s: [a.distance_2d, b.distance_2d] };
                        town_edges.push(&edge, walk_off_r, SIDEWALK_CURB_H, BRIDGE_DECK_DEPTH_M);
                    } else if masonry {
                        push_masonry_parapet_segment(
                            &mut bridge_stone_r,
                            ar_p,
                            br_p,
                            ra,
                            rb,
                            [va, vb],
                        );
                    } else {
                        push_parapet_segment(
                            &mut bridge_parapet_r,
                            ar_p,
                            br_p,
                            ra,
                            rb,
                            [va, vb],
                        );
                    }
                }
            }

            if seg_bridge && seg_bridge_kind == Some(BridgeKind::Deck) {
                let deck_depth = BRIDGE_DECK_DEPTH_M;
                let (span_start, span_end) = bridge_span_bounds[i].unwrap_or((i, i));
                let from_span_start = a.distance_2d - samples[span_start].distance_2d;
                let from_span_end = samples[span_end + 1].distance_2d - a.distance_2d;

                // Piers every 18 m, away from abutments and never inside a lower carriageway.
                if a.distance_2d - last_pier_s >= 18.0
                    && from_span_start > 4.0
                    && from_span_end > 4.0
                    && !near_lower_road(seg_mid, a.edge_idx, mid_y, road_grid, 2.0)
                {
                    last_pier_s = a.distance_2d;
                    let ground_y = terrain.sample_height(mid_x, mid_z) - 0.5;
                    let top_y = (mid_y - deck_depth + 0.05).min(mid_y - 0.25);
                    let pier_h = top_y - ground_y;
                    if pier_h >= 1.5 {
                        push_box(
                            &mut bridge_piers,
                            Point3::new(mid_x, ground_y, mid_z),
                            a.tangent_xz,
                            ra,
                            0.9,
                            pier_h as f32,
                            0.9,
                        );
                    }
                }

                // Abutments at the start and end of each contiguous bridge span: full under-deck
                // support when above ground, or flanking side cheeks outside the carriageway at
                // bank-level bridges so masonry never pokes up through the road surface.
                let is_span_start = i == span_start;
                let is_span_end = i == span_end;
                for (emit, end) in [(is_span_start, a), (is_span_end, b)] {
                    if !emit {
                        continue;
                    }
                    let ground_y = terrain.sample_height(end.pos.x, end.pos.z) - 0.4;
                    let clamped_top = (end.pos.y - deck_depth + 0.05).min(end.pos.y - 0.25);
                    if clamped_top > ground_y + 0.15
                        && !near_lower_road(end.pos.xz(), a.edge_idx, end.pos.y, road_grid, 1.5)
                    {
                        let height = clamped_top - ground_y;
                        push_box(
                            &mut bridge_abutment,
                            Point3::new(end.pos.x, ground_y, end.pos.z),
                            end.tangent_xz,
                            end.tangent_xz.perp(),
                            end.width_m + 1.2,
                            height as f32,
                            1.6,
                        );
                    } else {
                        let right_end = end.tangent_xz.perp();
                        let side_off = f64::from(end.width_m) * 0.5 + 0.58;
                        let base_y = end.pos.y - deck_depth - 0.35;
                        let cheek_h = (deck_depth + 0.85) as f32;
                        for sign in [-1.0_f64, 1.0_f64] {
                            let cx = end.pos.x + right_end.x * side_off * sign;
                            let cz = end.pos.z + right_end.z * side_off * sign;
                            if !near_same_level_road(
                                Point2::new(cx, cz),
                                a.edge_idx,
                                end.pos.y,
                                road_grid,
                                0.5,
                            ) {
                                push_box(
                                    &mut bridge_abutment,
                                    Point3::new(cx, base_y, cz),
                                    end.tangent_xz,
                                    right_end,
                                    0.65,
                                    cheek_h,
                                    1.6,
                                );
                            }
                        }
                    }
                }
            }
        }

        // La fábrica de sillería de los vanos que son arcos de piedra: los muros de
        // acompañamiento, las bóvedas y su pretil ya están hechos, aquí solo faltan las caras.
        // Va fuera del bucle por tramo porque un arco se traza de un estribo al otro, no de una
        // sección a la siguiente.
        let masonry_seg: Vec<bool> = seg_is_bridge
            .iter()
            .enumerate()
            .map(|(i, &bridged)| {
                bridged
                    && bridge_span_kind[i] == Some(BridgeKind::MasonryArch)
            })
            .collect();
        if masonry_seg.iter().any(|&m| m) {
            emit_masonry_span(
                samples,
                &masonry_seg,
                terrain,
                water,
                &mut bridge_stone_l,
                &mut bridge_stone_r,
                &mut bridge_stone_vault,
            );
        }

        // Ninguna marca longitudinal de ramal ni paso de cebra heurístico debe invadir la
        // plataforma de un grupo de cruces: se recortan antes de emitir las líneas de la principal
        // (que sí continúan por el cruce) y las marcas de detención en las bocas.
        clip_mesh_outside_platforms(&mut markings_mesh, platforms);

        emit_longitudinal_markings(samples, &mark_frames, &mut markings_mesh);

        // Regulación explícita (STOP y ceda el paso): en las bocas de entrada, nunca en el anillo.
        let mut regulated_mouths: Vec<Point2> = Vec::new();
        for &point in &self.street.stops {
            let Some(idx) = corridor_sample_idx_near(samples, point) else {
                continue;
            };
            let s = &samples[idx];
            if s.surface != RoadSurfaceType::Asphalt
                || self.street.road_tags(s.way_id).roundabout
                || !node_belongs_to_edge(point, s.edge_idx, road_grid)
            {
                continue;
            }
            let Some((draw_idx, draw_s, approach_dir)) = resolve_regulated_mouth_sample(
                samples,
                idx,
                point,
                junction_nodes,
                platforms,
                road_grid,
                is_main_corridor,
                false,
            ) else {
                continue;
            };
            // Behind the zebra crossing of the mouth, never on it.
            let back = crate::mouth_layout::set_back_from_crossings(
                draw_s.pos.xz(),
                approach_dir,
                f64::from(draw_s.width_m) * 0.5,
                &self.street.crossings,
            );
            let (draw_idx, draw_s) = match sample_upstream_on_edge(
                samples,
                draw_idx,
                &draw_s,
                approach_dir,
                back,
            ) {
                Some(moved) if back > 0.0 => (draw_idx, moved),
                _ => (draw_idx, draw_s),
            };
            let right = approach_dir.perp();
            let (_, _, normal) = road_edge_positions(&draw_s);
            let (lane_center_off, lane_span) =
                approach_lane_span(draw_s.width_m as f64, draw_s.lanes.max(1) as usize, draw_s.oneway);
            let bar_c = Point3::new(
                draw_s.pos.x + right.x * lane_center_off,
                draw_s.pos.y,
                draw_s.pos.z + right.z * lane_center_off,
            );
            let bar_u0 = (draw_s.distance_3d / MARKING_UV_TILE_M) as f32;
            let bar_u1 = ((draw_s.distance_3d + lane_span) / MARKING_UV_TILE_M) as f32;
            push_flat_mark_quad(
                &mut markings_mesh,
                bar_c,
                &draw_s,
                approach_dir,
                right,
                normal,
                STOP_BAR_HALF_DEPTH_M,
                lane_span * 0.5,
                false,
                bar_u0,
                bar_u1,
                true,
            );
            regulated_mouths.push(draw_s.pos.xz());

            // Word "STOP" 2.2 m upstream of the stop bar, when it fits cleanly on this approach.
            if let Some(word_s) =
                sample_upstream_on_edge(samples, draw_idx, &draw_s, approach_dir, 2.2)
            {
                let word_c = Point3::new(
                    word_s.pos.x + right.x * lane_center_off,
                    word_s.pos.y,
                    word_s.pos.z + right.z * lane_center_off,
                );
                let word_p = word_c.xz();
                let word_class = road_class(word_s.kind);
                let word_hw = word_s.width_m as f64 * 0.5;
                if !point_in_any_platform(word_p, platforms, 0.4)
                    && !overlapped_by_priority_asphalt(
                        word_p,
                        word_s.tangent_xz,
                        word_s.edge_idx,
                        word_class,
                        word_hw,
                        is_main_corridor,
                        road_grid,
                        junction_nodes,
                        0.4,
                    )
                {
                    emit_stop_word(
                        &mut markings_mesh,
                        word_c,
                        &word_s,
                        approach_dir,
                        right,
                        normal,
                        lane_span,
                        word_s.distance_3d,
                    );
                }
            }
        }

        // Give-way triangles and dashed line at OSM `highway=give_way` nodes and roundabout entries.
        for &(point, owner_edge) in give_ways {
            let Some(idx) = corridor_sample_idx_for_point(samples, point, owner_edge) else {
                continue;
            };
            let s = &samples[idx];
            if s.surface != RoadSurfaceType::Asphalt
                || self.street.road_tags(s.way_id).roundabout
                || (owner_edge.is_none() && !node_belongs_to_edge(point, s.edge_idx, road_grid))
            {
                continue;
            }
            let force_outside_ring = owner_edge.is_some();
            let Some((_, draw_s, approach_dir)) = resolve_regulated_mouth_sample(
                samples,
                idx,
                point,
                junction_nodes,
                platforms,
                road_grid,
                is_main_corridor,
                force_outside_ring,
            ) else {
                continue;
            };
            let (_, _, normal) = road_edge_positions(&draw_s);
            let apex = Point2::new(-approach_dir.x, -approach_dir.z);
            let right = approach_dir.perp();
            let (lane_center_off, lane_span) =
                approach_lane_span(draw_s.width_m as f64, draw_s.lanes.max(1) as usize, draw_s.oneway);
            let draw_pt = if force_outside_ring
                || point_in_any_platform(point, platforms, 0.3)
                || draw_s.pos.xz().dist(point) > 1.0
            {
                Point3::new(
                    draw_s.pos.x + right.x * lane_center_off,
                    draw_s.pos.y,
                    draw_s.pos.z + right.z * lane_center_off,
                )
            } else {
                Point3::new(
                    point.x + right.x * lane_center_off,
                    draw_s.pos.y,
                    point.z + right.z * lane_center_off,
                )
            };
            emit_give_way_triangles(
                &mut give_way_mesh,
                draw_pt,
                &draw_s,
                apex,
                apex.perp(),
                normal,
                lane_span as f32,
                draw_s.distance_3d,
            );
            let line_c = Point3::new(
                draw_pt.x + approach_dir.x * 0.35,
                draw_pt.y,
                draw_pt.z + approach_dir.z * 0.35,
            );
            emit_give_way_line(
                &mut markings_mesh,
                line_c,
                &draw_s,
                approach_dir,
                right,
                normal,
                lane_span,
                draw_s.distance_3d,
            );
            regulated_mouths.push(draw_s.pos.xz());
        }

        // Líneas de detención (M-4.1), a 5,15 m de cada nudo aislado o en las bocas fuera de cada
        // plataforma de cruce, donde no haya ya STOP ni ceda el paso explícito.
        emit_stop_bars(
            samples,
            junction_nodes,
            platforms,
            road_grid,
            &self.street,
            is_main_corridor,
            &regulated_mouths,
            &mut markings_mesh,
        );

        // OSM `highway=crossing` nodes: the zebra is painted where OSM says, never guessed.
        for &crossing in &self.street.crossings {
            let Some(s) = corridor_sample_near(samples, crossing) else {
                continue;
            };
            if s.surface != RoadSurfaceType::Asphalt
                || !node_belongs_to_edge(crossing, s.edge_idx, road_grid)
                || point_in_any_platform(crossing, platforms, 0.2)
                || overlapped_by_priority_asphalt(
                    crossing,
                    s.tangent_xz,
                    s.edge_idx,
                    road_class(s.kind),
                    s.width_m as f64 * 0.5,
                    is_main_corridor,
                    road_grid,
                    junction_nodes,
                    0.25,
                )
            {
                continue;
            }
            let (_, _, normal) = road_edge_positions(&s);
            emit_zebra_stripes(
                &mut markings_mesh,
                Point3::new(crossing.x, s.pos.y, crossing.z),
                &s,
                s.tangent_xz,
                s.tangent_xz.perp(),
                normal,
                s.width_m,
                s.distance_3d,
            );
        }

        self.emit_road_verges(
            samples,
            tag,
            terrain,
            water,
            road_grid,
            junction_nodes,
            platforms,
            terrain_uv,
            chunk_map,
        );

        let t_biondas = Instant::now();
        // Bridges in open country: their parapets get a guard-rail leading onto them.
        let rural_bridge: Vec<bool> = (0..seg_count)
            .map(|i| seg_is_bridge[i] && !point_is_urban(samples[i].pos.xz(), urban_areas))
            .collect();
        if !is_tunnel {
            let station: Vec<f64> = samples.iter().map(|s| s.distance_2d).collect();
            for (slot, side) in [-1.0_f64, 1.0_f64].into_iter().enumerate() {
                bridge_approach::require_barrier_at_bridge_ends(
                    &mut bionda_need[slot],
                    &rural_bridge,
                    &station,
                    |j| {
                        !seg_is_bridge[j]
                            && samples[j].kind != HighwayKind::Track
                            && barrier_line_is_clear(
                                &samples[j],
                                side,
                                BarrierKind::Bionda,
                                road_grid,
                                junction_nodes,
                                platforms,
                                urban_areas,
                            )
                    },
                );
            }
        }
        let mut barriers = BarrierReport::default();
        for (slot, side) in [-1.0_f64, 1.0_f64].into_iter().enumerate() {
            let (beam, collider) = if side < 0.0 {
                (&mut guardrail_left, &mut guardrail_col_left)
            } else {
                (&mut guardrail_right, &mut guardrail_col_right)
            };
            let laid = emit_biondas(
                &bionda_need[slot],
                &rural_bridge,
                samples,
                side,
                beam,
                collider,
                &mut guardrail_posts,
            );
            barriers.guardrail_m += laid.guardrail_m;
            barriers.guardrail_runs += laid.guardrail_runs;
            let (wall, block) = if side < 0.0 {
                (&mut parapet_left, &mut parapet_col_left)
            } else {
                (&mut parapet_right, &mut parapet_col_right)
            };
            let laid = emit_parapets(&parapet_need[slot], samples, side, wall, block);
            barriers.parapet_m += laid.parapet_m;
            barriers.parapet_runs += laid.parapet_runs;
        }
        barriers.guardrail_time = bionda_time + t_biondas.elapsed();
        self.barriers.add(barriers);
        self.delineators.add(delineators);
        // What an edge already has: a bionda on a paved road, a stone parapet on a track. Nothing
        // else is stacked on top of it.
        let mut barrier_need: [Vec<bool>; 2] = [vec![false; seg_count], vec![false; seg_count]];
        for slot in 0..2 {
            for i in 0..seg_count {
                barrier_need[slot][i] = bionda_need[slot][i] || parapet_need[slot][i];
            }
        }

        // Las pacas de paja van en el exterior de las curvas cerradas, y solo donde no hay
        // bionda: aquí ya se sabe qué tramos protege la barrera.
        if is_main_corridor && !is_tunnel {
            self.emit_stage_bales(
                samples,
                &barrier_need,
                urban_areas,
                road_grid,
                junction_nodes,
                terrain,
                chunk_map,
            );
        }

        for run in road_runs {
            self.insert_mesh(anchor, run.mesh, chunk_map);
        }
        self.insert_mesh(anchor, markings_mesh, chunk_map);
        self.insert_mesh(anchor, wear_mesh, chunk_map);
        self.insert_mesh(anchor, decal_mesh, chunk_map);
        self.insert_mesh(anchor, delineator_posts, chunk_map);
        self.insert_mesh(anchor, give_way_mesh, chunk_map);
        self.insert_mesh(anchor, shoulder_left, chunk_map);
        self.insert_mesh(anchor, shoulder_right, chunk_map);
        self.insert_mesh(anchor, bridge_deck, chunk_map);
        self.insert_mesh(anchor, bridge_piers, chunk_map);
        self.insert_mesh(anchor, bridge_abutment, chunk_map);
        self.insert_mesh(anchor, bridge_parapet_l, chunk_map);
        self.insert_mesh(anchor, bridge_parapet_r, chunk_map);
        self.insert_mesh(anchor, bridge_stone_l, chunk_map);
        self.insert_mesh(anchor, bridge_stone_r, chunk_map);
        self.insert_mesh(anchor, bridge_stone_vault, chunk_map);
        self.insert_mesh(anchor, town_edges.walk, chunk_map);
        self.insert_mesh(anchor, town_edges.railing, chunk_map);
        self.insert_mesh(anchor, town_edges.collider, chunk_map);
        self.insert_mesh(anchor, guardrail_left, chunk_map);
        self.insert_mesh(anchor, guardrail_right, chunk_map);
        self.insert_mesh(anchor, guardrail_col_left, chunk_map);
        self.insert_mesh(anchor, guardrail_col_right, chunk_map);
        self.insert_mesh(anchor, guardrail_posts, chunk_map);
        self.insert_mesh(anchor, parapet_left, chunk_map);
        self.insert_mesh(anchor, parapet_right, chunk_map);
        self.insert_mesh(anchor, parapet_col_left, chunk_map);
        self.insert_mesh(anchor, parapet_col_right, chunk_map);
    }

    #[allow(clippy::too_many_arguments)]
    fn emit_junction_discs(
        &self,
        graph: &RoadGraph,
        elevations: &ElevationSolution,
        active_edges: Option<&HashSet<usize>>,
        route_samples: &[Sample3D],
        main_edges: &HashSet<usize>,
        road_grid: &RoadSpatialGrid<'_>,
        grouped_node_ids: &HashSet<u64>,
        platforms: &mut [PlatformSpec],
        is_corridor_mode: bool,
        terrain: &dyn TerrainSampler,
        chunk_map: &mut BTreeMap<(i32, i32), Vec<MeshData>>,
    ) {
        const SIDES: usize = 12;
        // El disco rellena el hueco entre calzadas en un cruce, no es calzada: va por debajo del
        // firme para que el coche no note un escalón y para que no asome como una mancha oscura
        // sobre el asfalto. La altura sale de la sección real de la calzada (bombeo y peralte) y
        // estos centímetros son el margen de seguridad.
        const DISC_DROP_M: f64 = 0.14;
        // Los nodos se recorren en orden: el orden de un mapa de hash cambia de una tirada a
        // otra y los discos entrarían en el `.kn5` en otro orden.
        let mut node_stats: BTreeMap<u64, (usize, f64, bool, Vec<usize>)> = BTreeMap::new();
        for edge in &graph.edges {
            if !edge.kind.is_drivable() {
                continue;
            }
            if active_edges.is_some_and(|active| !active.contains(&edge.idx)) {
                continue;
            }
            let is_surface = !edge.tunnel && edge.layer >= 0;
            let w = edge.width_m as f64;
            for nid in [edge.from_node, edge.to_node] {
                let entry = node_stats.entry(nid).or_insert((0, 4.0, false, Vec::new()));
                entry.0 += 1;
                entry.1 = entry.1.max(w);
                entry.2 |= is_surface;
                if is_surface && !entry.3.contains(&edge.idx) {
                    entry.3.push(edge.idx);
                }
            }
        }

        for (nid, (drivable_count, max_w, any_surface, incident)) in node_stats {
            if drivable_count < 2 || !any_surface || grouped_node_ids.contains(&nid) {
                continue;
            }
            let Some(node) = graph.nodes.get(&nid) else {
                continue;
            };
            // Si las calzadas que llegan al nodo no están a la misma cota, no es un cruce de
            // verdad: son dos vías apiladas (una pasa por encima de la otra en OSM). Rellenar
            // el hueco con un disco deja una tercera superficie a medio camino y el coche cae
            // de una a otra. Sin disco, cada calzada conserva su rasante.
            let mut end_ys: Vec<f64> = Vec::new();
            for &idx in &incident {
                let Some(pts) = elevations.edge_points.get(idx) else {
                    continue;
                };
                let edge = &graph.edges[idx];
                let y = if edge.from_node == nid {
                    pts.first().map(|p| p.y)
                } else {
                    pts.last().map(|p| p.y)
                };
                if let Some(y) = y {
                    end_ys.push(y);
                }
            }
            if let (Some(lo), Some(hi)) = (
                end_ys.iter().copied().reduce(f64::min),
                end_ys.iter().copied().reduce(f64::max),
            ) {
                if hi - lo > 0.35 {
                    continue;
                }
            }
            let node_y = elevations
                .node_elevations
                .get(&nid)
                .copied()
                .unwrap_or_else(|| terrain.sample_height(node.pos.x, node.pos.z));
            let drop = DISC_DROP_M;
            // Las mismas muestras que usa la calzada para dibujarse: así el disco se apoya en la
            // superficie real (con el suavizado del trazado, el bombeo y el peralte), no en una
            // aproximación del eje que se queda corta en las curvas.
            let ribbon: Vec<Vec<Sample3D>> = incident
                .iter()
                // En modo corredor la calzada que se ve de las aristas de la ruta es
                // `route_samples` (con la rasante suavizada). La polilínea cruda de la solución
                // está a otra cota y dejaba el disco medio metro por debajo del firme.
                .filter(|&&idx| !(is_corridor_mode && main_edges.contains(&idx)))
                .filter_map(|&idx| {
                    let edge = graph.edges.get(idx)?;
                    let pts = elevations.edge_points.get(idx)?;
                    let mut samples = build_edge_samples(
                        pts,
                        edge,
                        edge.width_m,
                        edge.surface,
                        edge.kind,
                        edge.bridge,
                        edge.tunnel,
                    );
                    // El disco se apoya en las mismas secciones que la calzada dibujada, ya
                    // cosidas al cruce; si no, asomaba por el lado cuesta arriba.
                    refine_samples_near_ends(&mut samples, JUNCTION_STITCH_M, 2.0);
                    stitch_to_other_roads(
                        &mut samples,
                        edge.idx,
                        road_class(edge.kind),
                        edge.width_m as f64 * 0.5,
                        road_grid,
                        false,
                    );
                    Some(samples)
                })
                .chain(std::iter::once(if is_corridor_mode {
                    route_samples
                        .iter()
                        .filter(|s| s.pos.xz().dist(node.pos) <= 20.0)
                        .cloned()
                        .collect::<Vec<_>>()
                } else {
                    Vec::new()
                }))
                .collect();
            let disc_y_at = |p: Point2| -> f32 {
                (nearest_ribbon_surface(&ribbon, p)
                    .map(|(y, _)| y)
                    .unwrap_or(node_y)
                    - drop) as f32
            };
            let radius = (max_w * 0.52).clamp(2.5, 6.5);

            let mut disc = MeshData::new(
                format!("1ROAD_junction_{nid}"),
                "asphalt",
                SurfaceKind::Road,
                MeshMaterial::Asphalt,
                true,
            );
            let center = Vertex {
                pos: [node.pos.x as f32, disc_y_at(node.pos), node.pos.z as f32],
                normal: [0.0, 1.0, 0.0],
                uv: [0.5, 0.5],
            };
            // El disco se construye por anillos concéntricos: un solo abanico de centro a
            // borde unía puntos separados hasta 6 m y, sobre una rasante curvada, el triángulo
            // se salía por encima del asfalto entre dos vértices. Con anillos de ~1 m sigue la
            // superficie real.
            const RINGS: usize = 4;
            let mut previous: Vec<Vertex> = vec![center];
            for ring in 1..=RINGS {
                let r = radius * ring as f64 / RINGS as f64;
                let mut current: Vec<Vertex> = Vec::with_capacity(SIDES);
                for i in 0..SIDES {
                    let a0 = (i as f64) * std::f64::consts::TAU / (SIDES as f64);
                    let (s0, c0) = a0.sin_cos();
                    let p0_xz = Point2::new(node.pos.x + r * c0, node.pos.z + r * s0);
                    current.push(Vertex {
                        pos: [p0_xz.x as f32, disc_y_at(p0_xz), p0_xz.z as f32],
                        normal: [0.0, 1.0, 0.0],
                        uv: [(0.5 + 0.5 * c0 * r / radius) as f32,
                             (0.5 + 0.5 * s0 * r / radius) as f32],
                    });
                }
                for i in 0..SIDES {
                    let j = (i + 1) % SIDES;
                    if ring == 1 {
                        disc.push_tri(previous[0], current[j], current[i]);
                    } else {
                        disc.push_quad(previous[i], previous[j], current[j], current[i]);
                    }
                }
                previous = current;
            }
            self.insert_mesh(node.pos, disc, chunk_map);
        }

        for spec in platforms.iter_mut() {
            if let Some(mesh) =
                build_platform_mesh(spec, route_samples, road_grid, is_corridor_mode, terrain)
            {
                self.insert_mesh(spec.center, mesh, chunk_map);
            }
        }
    }

    /// Give-way stop points: OSM `highway=give_way` nodes (`None` owner) plus the entries to
    /// roundabouts (`Some(edge_idx)` owner). One-way exits leaving a roundabout never yield.
    fn collect_give_way_points(&self, graph: &RoadGraph) -> Vec<(Point2, Option<usize>)> {
        let ring_nodes: HashSet<u64> = graph
            .edges
            .iter()
            .filter(|e| self.street.road_tags(e.way_id).roundabout)
            .flat_map(|e| [e.from_node, e.to_node])
            .collect();
        let mut unique: Vec<(Point2, Option<usize>)> = Vec::new();
        for &point in &self.street.give_ways {
            if !unique.iter().any(|(p, o)| o.is_none() && p.dist(point) < 0.5) {
                unique.push((point, None));
            }
        }
        for edge in &graph.edges {
            if !edge.kind.is_drivable() || self.street.road_tags(edge.way_id).roundabout {
                continue;
            }
            let check_from = !edge.oneway;
            for (nid, is_entry) in [(edge.from_node, check_from), (edge.to_node, true)] {
                if is_entry && ring_nodes.contains(&nid) {
                    if let Some(node) = graph.nodes.get(&nid) {
                        if !unique
                            .iter()
                            .any(|(p, o)| *o == Some(edge.idx) && p.dist(node.pos) < 0.5)
                        {
                            unique.push((node.pos, Some(edge.idx)));
                        }
                    }
                }
            }
        }
        unique
    }

    /// Hay bales on the outside of the tight bends of the main route, one group per bend.
    ///
    /// `barrier_need[slot][segment]` is what the barrier pass already decided, so an edge a bionda
    /// or a parapet protects never takes bales. The stations are the route's own samples, which
    /// keeps the group on the real bend instead of on a resampled approximation of it.
    #[allow(clippy::too_many_arguments)]
    fn emit_stage_bales(
        &self,
        samples: &[Sample3D],
        barrier_need: &[Vec<bool>; 2],
        urban_areas: &[Vec<Point2>],
        road_grid: &RoadSpatialGrid<'_>,
        junction_nodes: &[(Point2, f64)],
        terrain: &dyn TerrainSampler,
        chunk_map: &mut BTreeMap<(i32, i32), Vec<MeshData>>,
    ) {
        if samples.len() < 2 {
            return;
        }
        // La curvatura de una sección sola tiñe la decisión de ruido: la media de cinco deja la
        // curva de verdad y quita el pico aislado, igual que hace la bionda.
        let probes: Vec<crate::stage_dressing::RouteProbe> = (0..samples.len())
            .map(|i| {
                let lo = i.saturating_sub(2);
                let hi = (i + 2).min(samples.len() - 1);
                let window = &samples[lo..=hi];
                let curvature =
                    window.iter().map(|s| s.curvature).sum::<f64>() / window.len() as f64;
                let segment = i.min(barrier_need[0].len().saturating_sub(1));
                let a = &samples[segment];
                let b = &samples[(segment + 1).min(samples.len() - 1)];
                let mid_x = (a.pos.x + b.pos.x) * 0.5;
                let mid_z = (a.pos.z + b.pos.z) * 0.5;
                crate::stage_dressing::RouteProbe {
                    pos: a.pos.xz(),
                    tangent: a.tangent_xz,
                    width_m: a.width_m,
                    curvature,
                    urban: point_is_urban(Point2::new(mid_x, mid_z), urban_areas)
                        || a.kind.is_urban(),
                    guardrail: [
                        barrier_need[0].get(segment).copied().unwrap_or(false),
                        barrier_need[1].get(segment).copied().unwrap_or(false),
                    ],
                }
            })
            .collect();

        let groups = crate::stage_dressing::plan_bale_groups(&probes);
        if groups.is_empty() {
            return;
        }
        // Cada grupo se mete en su propio trozo: el terreno de una curva no tiene por qué caer en
        // el mismo chunk que el de otra, y copiar la malla entera por ancla repetiría las pacas.
        for group in &groups {
            let crate::stage_dressing::StageProp::Bales { base, away } = group else {
                continue;
            };
            // The turn of a junction reads as a tight bend too: its outside is the other road.
            // A group that would stand on a carriageway or inside a junction is left out.
            let own_edge = samples
                .iter()
                .min_by(|a, b| {
                    a.pos.xz().dist(*base).total_cmp(&b.pos.xz().dist(*base))
                })
                .map(|s| s.edge_idx)
                .unwrap_or(usize::MAX);
            let reach = crate::stage_dressing::BALE_LENGTH_M * 2.0;
            let probes_around = [
                *base,
                Point2::new(base.x + away.x * reach, base.z + away.z * reach),
                Point2::new(base.x - away.z * reach, base.z + away.x * reach),
                Point2::new(base.x + away.z * reach, base.z - away.x * reach),
            ];
            if probes_around.iter().any(|p| {
                near_other_road(*p, own_edge, road_grid, 1.0)
                    || near_junction(*p, junction_nodes, 1.0, 6.0)
            }) {
                continue;
            }
            let mut mesh = MeshData::new(
                "stage_bales",
                "straw_bale",
                SurfaceKind::Wall,
                MeshMaterial::StrawBale,
                false,
            );
            // A pile stands on flat verge beside the road: on a cut face or over a drop it would
            // hang in the air or bury itself.
            let road_y = samples
                .iter()
                .min_by(|a, b| a.pos.xz().dist(*base).total_cmp(&b.pos.xz().dist(*base)))
                .map_or(0.0, |s| s.pos.y);
            let along = Point2::new(-away.z, away.x);
            let half_length = crate::stage_dressing::BALE_LENGTH_M
                * crate::stage_dressing::BALES_BOTTOM as f64
                * 0.5;
            let heights = [-half_length, 0.0, half_length].map(|d| {
                let (x, z) = (base.x + along.x * d, base.z + along.z * d);
                stitched_terrain_height(
                    x,
                    z,
                    terrain,
                    road_grid,
                    &RoadScan::at(x, z, road_grid),
                    &self.config.verge,
                )
            });
            if heights.iter().any(|h| (h - road_y).abs() > BALE_MAX_DROP_M) {
                continue;
            }
            let ground_y = heights.iter().copied().fold(f64::INFINITY, f64::min);
            crate::stage_dressing::push_bale_group(&mut mesh, *base, *away, ground_y);
            self.insert_mesh(*base, mesh, chunk_map);
        }
    }

    /// Racing kerbs for detected high-curvature/raceway corners.
    fn emit_racing_kerbs(
        &self,
        solved: &SolvedTrack,
        samples: &[Sample3D],
        chunk_map: &mut BTreeMap<(i32, i32), Vec<MeshData>>,
    ) {
        if samples.len() < 2 {
            return;
        }
        for (k_idx, zone) in solved.kerb_zones.iter().enumerate() {
            let mut kerb = MeshData::new(
                format!("1KERB_{k_idx}"),
                "kerb",
                SurfaceKind::Kerb,
                MeshMaterial::Kerb,
                true,
            );
            let side_sign = match zone.side {
                crate::graph::KerbSide::Left => -1.0,
                crate::graph::KerbSide::Right => 1.0,
            };
            let mut anchor = None;
            for w in samples.windows(2) {
                let a = &w[0];
                let b = &w[1];
                if b.distance_2d < zone.start_distance_m || a.distance_2d > zone.end_distance_m {
                    continue;
                }
                if anchor.is_none() {
                    anchor = Some(a.pos.xz());
                }
                let (al, ar, _) = road_edge_positions(a);
                let (bl, br, _) = road_edge_positions(b);
                let inner_a = if side_sign < 0.0 { al } else { ar };
                let inner_b = if side_sign < 0.0 { bl } else { br };
                let ra = a.tangent_xz.perp().scale(side_sign);
                let rb = b.tangent_xz.perp().scale(side_sign);
                let outer_a = Point3::new(inner_a.x + ra.x * 0.65, inner_a.y + 0.08, inner_a.z + ra.z * 0.65);
                let outer_b = Point3::new(inner_b.x + rb.x * 0.65, inner_b.y + 0.08, inner_b.z + rb.z * 0.65);
                let va = a.distance_2d as f32 * 0.5;
                let vb = b.distance_2d as f32 * 0.5;
                kerb.push_quad(
                    Vertex { pos: inner_a.to_f32_array(), normal: [0.0, 1.0, 0.0], uv: [0.0, va] },
                    Vertex { pos: outer_a.to_f32_array(), normal: [0.0, 1.0, 0.0], uv: [1.0, va] },
                    Vertex { pos: outer_b.to_f32_array(), normal: [0.0, 1.0, 0.0], uv: [1.0, vb] },
                    Vertex { pos: inner_b.to_f32_array(), normal: [0.0, 1.0, 0.0], uv: [0.0, vb] },
                );
            }
            if let Some(anc) = anchor {
                self.insert_mesh(anc, kerb, chunk_map);
            }
        }

    }

    /// Borde de la carretera entre el arcén y el terreno natural: cuneta, talud de terraplén o de
    /// desmonte y muro de contención. El terreno de debajo se hunde lo justo para que esta malla
    /// sea la que se ve, y su última fila se entierra por debajo del terreno natural.
    #[allow(clippy::too_many_arguments)]
    #[allow(clippy::too_many_arguments)]
    fn emit_road_verges(
        &self,
        samples: &[Sample3D],
        tag: &str,
        terrain: &dyn TerrainSampler,
        water: Option<&WaterPlan>,
        road_grid: &RoadSpatialGrid<'_>,
        junction_nodes: &[(Point2, f64)],
        platforms: &[PlatformSpec],
        terrain_uv: [f64; 4],
        chunk_map: &mut BTreeMap<(i32, i32), Vec<MeshData>>,
    ) {
        if samples.len() < 2 {
            return;
        }
        let cfg = &self.config.verge;
        let concrete_tile = MeshMaterial::Concrete.uv_tile_m();
        let dirt_tile = MeshMaterial::Dirt.uv_tile_m();
        let rock_tile = MeshMaterial::Rock.uv_tile_m();
        let mut grass = [
            MeshData::new(
                format!("1GRASS_verge_l_{tag}"),
                "grass",
                SurfaceKind::Grass,
                MeshMaterial::Grass,
                true,
            ),
            MeshData::new(
                format!("1GRASS_verge_r_{tag}"),
                "grass",
                SurfaceKind::Grass,
                MeshMaterial::Grass,
                true,
            ),
        ];
        let mut slope_mesh = [
            MeshData::new(
                format!("1GRASS_verge_l_slope_{tag}"),
                "dirt",
                SurfaceKind::Dirt,
                MeshMaterial::Dirt,
                true,
            ),
            MeshData::new(
                format!("1GRASS_verge_r_slope_{tag}"),
                "dirt",
                SurfaceKind::Dirt,
                MeshMaterial::Dirt,
                true,
            ),
        ];
        // La cara de roca es el mismo talud del borde con otra textura, en su propia malla porque
        // el material va por malla.
        let mut rock_mesh = [
            MeshData::new(
                format!("1GRASS_verge_l_rock_{tag}"),
                "rock",
                SurfaceKind::Dirt,
                MeshMaterial::Rock,
                true,
            ),
            MeshData::new(
                format!("1GRASS_verge_r_rock_{tag}"),
                "rock",
                SurfaceKind::Dirt,
                MeshMaterial::Rock,
                true,
            ),
        ];
        let mut ditch = [
            MeshData::new(
                format!("1GRAVEL_drain_l_{tag}"),
                "gravel_shoulder",
                SurfaceKind::Gravel,
                MeshMaterial::Shoulder,
                true,
            ),
            MeshData::new(
                format!("1GRAVEL_drain_r_{tag}"),
                "gravel_shoulder",
                SurfaceKind::Gravel,
                MeshMaterial::Shoulder,
                true,
            ),
        ];
        let mut wall = [
            MeshData::new(
                format!("1WALL_retaining_l_{tag}"),
                "wall_concrete",
                SurfaceKind::Wall,
                MeshMaterial::Concrete,
                true,
            ),
            MeshData::new(
                format!("1WALL_retaining_r_{tag}"),
                "wall_concrete",
                SurfaceKind::Wall,
                MeshMaterial::Concrete,
                true,
            ),
        ];
        // Fuera del pueblo el desmonte de cinco o seis metros es una cara de roca cortada, no un
        // muro de hormigón: un frente gris liso a media ladera canta en una carretera de monte.
        // Conserva el prefijo `1WALL_retaining` (colisión de muro y mismos límites de altura).
        let mut rock_wall = [
            MeshData::new(
                format!("1WALL_retaining_rock_l_{tag}"),
                "rock",
                SurfaceKind::Wall,
                MeshMaterial::Rock,
                true,
            ),
            MeshData::new(
                format!("1WALL_retaining_rock_r_{tag}"),
                "rock",
                SurfaceKind::Wall,
                MeshMaterial::Rock,
                true,
            ),
        ];

        for w in samples.windows(2) {
            let a = &w[0];
            let b = &w[1];
            if a.is_bridge || b.is_bridge || a.is_tunnel || b.is_tunnel {
                continue;
            }
            if a.kind == HighwayKind::Footway {
                continue;
            }
            // En la calle el borde también se cose al terreno, pero sin cuneta ni muro: un
            // terraplén de hierba. Sin él, una calle en ladera acaba en un escalón vertical de
            // medio metro contra el terreno y se ve el faldón negro por debajo del firme.
            let street = a.kind.is_urban() || b.kind.is_urban();
            let street_cfg;
            let cfg = if street {
                street_cfg = VergeConfig {
                    ditch_depth_m: 0.0,
                    ..*cfg
                };
                &street_cfg
            } else {
                cfg
            };
            let span = a.pos.xz().dist(b.pos.xz());
            let steps = ((span / 5.0).ceil() as usize).max(1);
            for k in 0..steps {
                let t0 = k as f64 / steps as f64;
                let t1 = (k + 1) as f64 / steps as f64;
                let sa = lerp_sample_3d(a, b, t0);
                let sb = lerp_sample_3d(a, b, t1);
                for (side_idx, side) in [-1.0_f64, 1.0].iter().enumerate() {
                    let drop_m = if street { 0.0 } else { 0.08 };
                    let pa = verge_side(
                        &sa, *side, terrain, water, road_grid, junction_nodes, platforms, cfg,
                        drop_m,
                    );
                    let pb = verge_side(
                        &sb, *side, terrain, water, road_grid, junction_nodes, platforms, cfg,
                        drop_m,
                    );
                    let mid_base = Point2::new(
                        0.5 * (pa.base.x + pb.base.x),
                        0.5 * (pa.base.z + pb.base.z),
                    );
                    if near_junction(mid_base, junction_nodes, 0.75, 2.0)
                        || near_other_road(mid_base, sa.edge_idx, road_grid, 0.3)
                        || point_in_any_platform(mid_base, platforms, 0.3)
                    {
                        continue;
                    }
                    let grass_mesh = &mut grass[side_idx];

                    let mid_sh = verge_world(&sa, *side, -0.5 * SHOULDER_W)
                        .lerp(verge_world(&sb, *side, -0.5 * SHOULDER_W), 0.5);
                    if !pa.blocked
                        && !pb.blocked
                        && !near_junction(mid_sh, junction_nodes, 0.75, 1.5)
                        && !near_other_road(mid_sh, sa.edge_idx, road_grid, 0.3)
                    {
                        let ya_in = clamp_below_other_roads(
                            verge_world(&sa, *side, -SHOULDER_W),
                            pa.shoulder_y - if street { 0.0 } else { 0.02 },
                            sa.edge_idx,
                            road_grid,
                            water,
                        );
                        let ya_out = clamp_below_other_roads(
                            verge_world(&sa, *side, 0.0),
                            pa.shoulder_y - if street { 0.0 } else { 0.02 },
                            sa.edge_idx,
                            road_grid,
                            water,
                        );
                        let yb_in = clamp_below_other_roads(
                            verge_world(&sb, *side, -SHOULDER_W),
                            pb.shoulder_y - if street { 0.0 } else { 0.02 },
                            sb.edge_idx,
                            road_grid,
                            water,
                        );
                        let yb_out = clamp_below_other_roads(
                            verge_world(&sb, *side, 0.0),
                            pb.shoulder_y - if street { 0.0 } else { 0.02 },
                            sb.edge_idx,
                            road_grid,
                            water,
                        );
                        // Arcén de hierba: del borde del firme al borde exterior de la grava.
                        push_verge_quad(
                            grass_mesh,
                            &sa,
                            &sb,
                            *side,
                            (-SHOULDER_W, ya_in),
                            (0.0, ya_out),
                            (-SHOULDER_W, yb_in),
                            (0.0, yb_out),
                            terrain_uv,
                        );
                    }

                    if pa.section.wall || pb.section.wall {
                        // La cara del muro llega hasta el terreno que retiene, un metro por
                        // detrás del borde del arcén, sin pasar del máximo de la configuración:
                        // el terreno de más arriba lo resuelve la ladera que sigue.
                        let ground_a =
                            (pa.ground_at(terrain, water, WALL_BACK_M) - pa.shoulder_y).clamp(-cfg.wall_cut_m, cfg.wall_cut_m)
                                + pa.shoulder_y;
                        let ground_b =
                            (pb.ground_at(terrain, water, WALL_BACK_M) - pb.shoulder_y).clamp(-cfg.wall_cut_m, cfg.wall_cut_m)
                                + pb.shoulder_y;
                        let (low_a, high_a) = if ground_a < pa.shoulder_y {
                            (ground_a, pa.shoulder_y)
                        } else {
                            (pa.shoulder_y, ground_a)
                        };
                        let (low_b, high_b) = if ground_b < pb.shoulder_y {
                            (ground_b, pb.shoulder_y)
                        } else {
                            (pb.shoulder_y, ground_b)
                        };
                        let (wall_mesh, wall_tile) = if street {
                            (&mut wall[side_idx], concrete_tile)
                        } else {
                            (&mut rock_wall[side_idx], rock_tile)
                        };
                        push_wall_quad(
                            wall_mesh,
                            &sa,
                            &sb,
                            *side,
                            high_a,
                            high_b,
                            low_a,
                            low_b,
                            wall_tile,
                            [
                                sa.distance_3d as f32 / wall_tile,
                                sb.distance_3d as f32 / wall_tile,
                            ],
                        );
                        continue;
                    }

                    if pa.blocked || pb.blocked {
                        continue;
                    }

                    // Prevent section rays from crossing on the inside of tight curves.
                    let pa0 = verge_world(&sa, *side, 0.0);
                    let pb0 = verge_world(&sb, *side, 0.0);
                    let pa1 = verge_world(&sa, *side, 1.0);
                    let pb1 = verge_world(&sb, *side, 1.0);
                    let base_prog = (pb0 - pa0).dot(sa.tangent_xz);
                    let rate_prog = ((pb1 - pa1) - (pb0 - pa0)).dot(sa.tangent_xz);
                    let u_fold = if base_prog > 1e-4 && rate_prog < -1e-4 {
                        (0.85 * base_prog / (-rate_prog)).max(0.0)
                    } else {
                        MAX_VERGE_REACH_M
                    };

                    let u_far = DITCH_LIP_M + 2.0 * DITCH_HALF_M;
                    let u_max = pa.extent.max(pb.extent).min(u_fold);

                    // Cuneta triangular: grava solo cuando el desmonte abre una cuneta de verdad.
                    // En el llano la vaguada de pocos centímetros va con la hierba de la ortofoto:
                    // una banda de grava de 1,4 m junto al firme no existe en la carretera real.
                    let gravel_ditch = pa.section.ground_y - pa.section.shoulder_y
                        >= DITCH_GRAVEL_CUT_M
                        && pb.section.ground_y - pb.section.shoulder_y >= DITCH_GRAVEL_CUT_M;
                    // La cuneta arranca en el borde exterior del arcén: si la primera fila cae en el
                    // labio, entre el arcén y el labio solo queda el terreno, que va hundido bajo
                    // el perfil, y se ve una ranura de medio metro contra el arcén.
                    let ditch_rows = [0.0, DITCH_LIP_M, DITCH_LIP_M + DITCH_HALF_M, u_far];
                    for pair in ditch_rows.windows(2) {
                        let (u0, u1) = (pair[0], pair[1]);
                        if u1 > u_max {
                            continue;
                        }
                        let mesh = if gravel_ditch {
                            &mut ditch[side_idx]
                        } else {
                            &mut grass[side_idx]
                        };
                        let y0a = clamp_below_other_roads(
                            pa.point(u0),
                            pa.section.profile_y(u0),
                            sa.edge_idx,
                            road_grid,
                            water,
                        );
                        let y1a = clamp_below_other_roads(
                            pa.point(u1),
                            pa.section.profile_y(u1),
                            sa.edge_idx,
                            road_grid,
                            water,
                        );
                        let y0b = clamp_below_other_roads(
                            pb.point(u0),
                            pb.section.profile_y(u0),
                            sb.edge_idx,
                            road_grid,
                            water,
                        );
                        let y1b = clamp_below_other_roads(
                            pb.point(u1),
                            pb.section.profile_y(u1),
                            sb.edge_idx,
                            road_grid,
                            water,
                        );
                        push_verge_quad(
                            mesh,
                            &sa,
                            &sb,
                            *side,
                            (u0, y0a),
                            (u1, y1a),
                            (u0, y0b),
                            (u1, y1b),
                            terrain_uv,
                        );
                    }

                    if u_max <= u_far + 1e-3 {
                        continue;
                    }

                    let row_y = |p: &VergeSide, edge_idx: usize, u: f64| -> f64 {
                        let natural = p.ground_at(terrain, water, u);
                        let y_blend = p.section.blended_profile_y(u, natural);
                        let y = if u > p.extent {
                            let t = ((u - p.extent) / 1.5).clamp(0.0, 1.0);
                            let target = p.section.terrain_y(u, natural) - 0.04;
                            y_blend + (target - y_blend) * t
                        } else {
                            y_blend
                        };
                        clamp_below_other_roads(p.point(u), y, edge_idx, road_grid, water)
                    };
                    let mut rows: Vec<f64> = Vec::new();
                    for &u in &[
                        2.85_f64, 3.8, 5.0, 6.5, 8.5, 11.0, 14.5, 19.0, 24.0, 30.0, 38.0,
                    ] {
                        if u < u_max
                            && rows.last().is_none_or(|&last: &f64| u - last > 0.6)
                            && u > u_far + 0.6
                        {
                            rows.push(u);
                        }
                    }
                    rows.push(u_max);
                    let mut prev = u_far;
                    let mut prev_ya = clamp_below_other_roads(
                        pa.point(prev),
                        pa.section.profile_y(prev),
                        sa.edge_idx,
                        road_grid,
                        water,
                    );
                    let mut prev_yb = clamp_below_other_roads(
                        pb.point(prev),
                        pb.section.profile_y(prev),
                        sb.edge_idx,
                        road_grid,
                        water,
                    );
                    let mut prev_arc_a = 0.0_f64;
                    let mut prev_arc_b = 0.0_f64;
                    let mut last_steep = false;
                    let mut last_rock = false;
                    for &u in &rows {
                        if u <= prev + 1e-3 {
                            continue;
                        }
                        let ya = row_y(&pa, sa.edge_idx, u);
                        let yb = row_y(&pb, sb.edge_idx, u);
                        let du = u - prev;
                        let arc_a = prev_arc_a + du.hypot(ya - prev_ya);
                        let arc_b = prev_arc_b + du.hypot(yb - prev_yb);
                        let slope_a = (ya - prev_ya) / du.max(1e-3);
                        let slope_b = (yb - prev_yb) / du.max(1e-3);
                        let ny_a = 1.0 / (slope_a * slope_a + 1.0).sqrt();
                        let ny_b = 1.0 / (slope_b * slope_b + 1.0).sqrt();
                        let steep = ny_a.min(ny_b) < 0.75;
                        // Una cara de desmonte de metro y medio o más con el talud pasado es roca.
                        let rock = pa.section.is_rock_face() && pb.section.is_rock_face();
                        last_steep = steep;
                        last_rock = rock;
                        if steep || rock {
                            let (mesh, tile) = if rock {
                                (&mut rock_mesh[side_idx], rock_tile)
                            } else {
                                (&mut slope_mesh[side_idx], dirt_tile)
                            };
                            push_verge_slope_quad(
                                mesh,
                                &sa,
                                &sb,
                                *side,
                                (prev, prev_ya, prev_arc_a),
                                (u, ya, arc_a),
                                (prev, prev_yb, prev_arc_b),
                                (u, yb, arc_b),
                                tile,
                            );
                        } else {
                            push_verge_quad(
                                &mut grass[side_idx],
                                &sa,
                                &sb,
                                *side,
                                (prev, prev_ya),
                                (u, ya),
                                (prev, prev_yb),
                                (u, yb),
                                terrain_uv,
                            );
                        }
                        prev = u;
                        prev_ya = ya;
                        prev_yb = yb;
                        prev_arc_a = arc_a;
                        prev_arc_b = arc_b;
                    }

                    // Última fila: se entierra por debajo del terreno para que no quede costura.
                    let close_u = (prev + 0.9).min(u_fold);
                    if close_u > prev + 0.05 {
                        let end_ya = clamp_below_other_roads(
                            pa.point(close_u),
                            pa.section.terrain_y(close_u, pa.ground_at(terrain, water, prev)) - 0.25,
                            sa.edge_idx,
                            road_grid,
                            water,
                        );
                        let end_yb = clamp_below_other_roads(
                            pb.point(close_u),
                            pb.section.terrain_y(close_u, pb.ground_at(terrain, water, prev)) - 0.25,
                            sb.edge_idx,
                            road_grid,
                            water,
                        );
                        if last_steep || last_rock {
                            let end_arc_a = prev_arc_a + (close_u - prev).hypot(end_ya - prev_ya);
                            let end_arc_b = prev_arc_b + (close_u - prev).hypot(end_yb - prev_yb);
                            let (mesh, tile) = if last_rock {
                                (&mut rock_mesh[side_idx], rock_tile)
                            } else {
                                (&mut slope_mesh[side_idx], dirt_tile)
                            };
                            push_verge_slope_quad(
                                mesh,
                                &sa,
                                &sb,
                                *side,
                                (prev, prev_ya, prev_arc_a),
                                (close_u, end_ya, end_arc_a),
                                (prev, prev_yb, prev_arc_b),
                                (close_u, end_yb, end_arc_b),
                                tile,
                            );
                        } else {
                            push_verge_quad(
                                &mut grass[side_idx],
                                &sa,
                                &sb,
                                *side,
                                (prev, prev_ya),
                                (close_u, end_ya),
                                (prev, prev_yb),
                                (close_u, end_yb),
                                terrain_uv,
                            );
                        }
                    }
                }
            }
        }

        let anchor = samples[0].pos.xz();
        for mut mesh in grass {
            clip_mesh_outside_platforms(&mut mesh, platforms);
            self.insert_mesh(anchor, mesh, chunk_map);
        }
        for mut mesh in slope_mesh {
            clip_mesh_outside_platforms(&mut mesh, platforms);
            self.insert_mesh(anchor, mesh, chunk_map);
        }
        for mut mesh in rock_mesh {
            clip_mesh_outside_platforms(&mut mesh, platforms);
            self.insert_mesh(anchor, mesh, chunk_map);
        }
        for mut mesh in ditch {
            clip_mesh_outside_platforms(&mut mesh, platforms);
            self.insert_mesh(anchor, mesh, chunk_map);
        }
        for mut mesh in wall.into_iter().chain(rock_wall) {
            clip_mesh_outside_platforms(&mut mesh, platforms);
            self.insert_mesh(anchor, mesh, chunk_map);
        }
    }

    /// Urban sidewalks built from a real curb cross-section: horizontal walking surface, the
    /// vertical kerb face against the carriageway and an outer skirt down to the stitched terrain.
    #[allow(clippy::too_many_arguments)]
    fn emit_sidewalks(
        &self,
        samples: &[Sample3D],
        tag: &str,
        urban_areas: &[Vec<Point2>],
        junction_nodes: &[(Point2, f64)],
        platforms: &[PlatformSpec],
        road_grid: &RoadSpatialGrid<'_>,
        terrain: &dyn TerrainSampler,
        chunk_map: &mut BTreeMap<(i32, i32), Vec<MeshData>>,
    ) {
        const CURB_H: f64 = 0.14;
        const STEP_M: f64 = 4.0;
        if samples.len() < 2 {
            return;
        }
        let pavement = SurfaceKind::Pavement;
        let pavement_tile = MeshMaterial::Pavement.uv_tile_m();
        let curb_tile = MeshMaterial::Curb.uv_tile_m();
        let prefix = pavement.ac_prefix();
        let mut sidewalk_l = MeshData::new(
            format!("{prefix}_sidewalk_l_{tag}"),
            "pavement",
            pavement,
            MeshMaterial::Pavement,
            true,
        );
        let mut sidewalk_r = MeshData::new(
            format!("{prefix}_sidewalk_r_{tag}"),
            "pavement",
            pavement,
            MeshMaterial::Pavement,
            true,
        );
        let mut curb_l = MeshData::new(
            format!("{prefix}_curb_l_{tag}"),
            "pavement",
            pavement,
            MeshMaterial::Curb,
            true,
        );
        let mut curb_r = MeshData::new(
            format!("{prefix}_curb_r_{tag}"),
            "pavement",
            pavement,
            MeshMaterial::Curb,
            true,
        );
        let anchor = samples[0].pos.xz();

        for w in samples.windows(2) {
            let a = &w[0];
            let b = &w[1];
            if a.is_tunnel || b.is_tunnel {
                continue;
            }
            // La acera del tablero es la misma calle: no se corta en el puente. Lo que cambia es
            // de dónde cuelga: del canto del tablero, no del cauce que pasa por debajo.
            let on_bridge = a.is_bridge || b.is_bridge;
            let [width_l, width_r] = self.street.sidewalk_widths_for_edge(
                a.edge_idx,
                a.way_id,
                a.kind,
                point_is_urban(a.pos.xz(), urban_areas),
            );
            let (left, right) = (width_l > 0.0, width_r > 0.0);
            if !left && !right {
                continue;
            }

            // Cap the window length so junction cuts land within a couple of meters.
            let span = a.pos.xz().dist(b.pos.xz()).max(1e-6);
            let steps = ((span / STEP_M).ceil() as usize).max(1);
            for k in 0..steps {
                let sa = lerp_sample_3d(a, b, k as f64 / steps as f64);
                let sb = lerp_sample_3d(a, b, (k + 1) as f64 / steps as f64);
                let (al, ar, _) = road_edge_positions(&sa);
                let (bl, br, _) = road_edge_positions(&sb);
                let ra = sa.tangent_xz.perp();
                let rb = sb.tangent_xz.perp();
                let va = (sa.distance_2d / pavement_tile as f64) as f32;
                let vb = (sb.distance_2d / pavement_tile as f64) as f32;
                let va_curb = (sa.distance_2d / curb_tile as f64) as f32;
                let vb_curb = (sb.distance_2d / curb_tile as f64) as f32;

                let sides = [
                    (&mut sidewalk_l, &mut curb_l, left, -1.0, width_l),
                    (&mut sidewalk_r, &mut curb_r, right, 1.0, width_r),
                ];
                for (top_mesh, curb_mesh, enabled, sign, width) in sides {
                    if !enabled {
                        continue;
                    }
                    let inner_a = if sign < 0.0 { al } else { ar };
                    let inner_b = if sign < 0.0 { bl } else { br };
                    let dir_a = Point2::new(ra.x * sign, ra.z * sign);
                    let dir_b = Point2::new(rb.x * sign, rb.z * sign);
                    let top_a = Point3::new(inner_a.x, inner_a.y + CURB_H, inner_a.z);
                    let top_b = Point3::new(inner_b.x, inner_b.y + CURB_H, inner_b.z);
                    let out_a = Point3::new(
                        inner_a.x + dir_a.x * width,
                        inner_a.y + CURB_H,
                        inner_a.z + dir_a.z * width,
                    );
                    let out_b = Point3::new(
                        inner_b.x + dir_b.x * width,
                        inner_b.y + CURB_H,
                        inner_b.z + dir_b.z * width,
                    );

                    // Sidewalks stop at junctions and never cross another carriageway.
                    let mid_in =
                        Point2::new(0.5 * (inner_a.x + inner_b.x), 0.5 * (inner_a.z + inner_b.z));
                    let mid_out = Point2::new(0.5 * (out_a.x + out_b.x), 0.5 * (out_a.z + out_b.z));
                    if near_junction(mid_in, junction_nodes, 0.75, 1.0)
                        || near_junction(mid_out, junction_nodes, 0.75, 1.0)
                        || near_other_road(mid_in, sa.edge_idx, road_grid, 0.05)
                        || near_other_road(mid_out, sa.edge_idx, road_grid, 0.05)
                        || point_in_any_platform(mid_in, platforms, 0.5)
                        || point_in_any_platform(mid_out, platforms, 0.5)
                    {
                        continue;
                    }

                    let u_span = (width / pavement_tile as f64) as f32;
                    top_mesh.push_quad(
                        Vertex { pos: out_a.to_f32_array(), normal: [0.0, 1.0, 0.0], uv: [0.0, va] },
                        Vertex { pos: top_a.to_f32_array(), normal: [0.0, 1.0, 0.0], uv: [u_span, va] },
                        Vertex { pos: top_b.to_f32_array(), normal: [0.0, 1.0, 0.0], uv: [u_span, vb] },
                        Vertex { pos: out_b.to_f32_array(), normal: [0.0, 1.0, 0.0], uv: [0.0, vb] },
                    );
                    push_vertical_strip(
                        curb_mesh,
                        inner_a,
                        inner_b,
                        CURB_H as f32,
                        [-dir_a.x as f32, 0.0, -dir_a.z as f32],
                        va_curb,
                        vb_curb,
                    );
                    let (ground_a, ground_b) = if on_bridge {
                        // El canto del tablero sostiene la acera: colgarla del cauce la dejaría
                        // como una pared de baldosa hasta el agua.
                        (inner_a.y - SIDEWALK_DECK_DEPTH, inner_b.y - SIDEWALK_DECK_DEPTH)
                    } else {
                        (
                            stitched_terrain_height(
                                out_a.x,
                                out_a.z,
                                terrain,
                                road_grid,
                                &RoadScan::at(out_a.x, out_a.z, road_grid),
                                &self.config.verge,
                            ) - 0.02,
                            stitched_terrain_height(
                                out_b.x,
                                out_b.z,
                                terrain,
                                road_grid,
                                &RoadScan::at(out_b.x, out_b.z, road_grid),
                                &self.config.verge,
                            ) - 0.02,
                        )
                    };
                    let height = ((top_a.y - ground_a).max(0.0)) as f32;
                    if height > 0.01 {
                        push_vertical_strip(
                            top_mesh,
                            Point3::new(out_a.x, ground_a, out_a.z),
                            Point3::new(out_b.x, ground_b, out_b.z),
                            height,
                            [dir_a.x as f32, 0.0, dir_a.z as f32],
                            va,
                            vb,
                        );
                    }
                    if on_bridge {
                        // Cara inferior de la losa de la acera, para que el tablero cierre.
                        let (p0, p1, p2, p3) = if sign < 0.0 {
                            (inner_a, out_a, out_b, inner_b)
                        } else {
                            (out_a, inner_a, inner_b, out_b)
                        };
                        let at = |p: Point3| [p.x as f32, ground_a as f32, p.z as f32];
                        top_mesh.push_quad(
                            Vertex { pos: at(p0), normal: [0.0, -1.0, 0.0], uv: [0.0, va] },
                            Vertex { pos: at(p1), normal: [0.0, -1.0, 0.0], uv: [1.0, va] },
                            Vertex { pos: at(p2), normal: [0.0, -1.0, 0.0], uv: [1.0, vb] },
                            Vertex { pos: at(p3), normal: [0.0, -1.0, 0.0], uv: [0.0, vb] },
                        );
                    }
                }
            }
        }

        self.insert_mesh(anchor, sidewalk_l, chunk_map);
        self.insert_mesh(anchor, sidewalk_r, chunk_map);
        self.insert_mesh(anchor, curb_l, chunk_map);
        self.insert_mesh(anchor, curb_r, chunk_map);
    }

    /// The start and finish arches of a stage, in the shape of a rally arch: two latticed legs
    /// clear of the carriageway and a painted banner across the line.
    fn emit_gantries(
        &self,
        solved: &SolvedTrack,
        samples: &[Sample3D],
        terrain: &dyn TerrainSampler,
        urban_areas: &[Vec<Point2>],
        chunk_map: &mut BTreeMap<(i32, i32), Vec<MeshData>>,
    ) {
        if samples.is_empty() {
            return;
        }
        let urban_at = |x: f64, z: f64| point_is_urban(Point2::new(x, z), urban_areas);
        let dressing = crate::stage_dressing::plan_stage_dressing(solved, &urban_at);
        if dressing.arches.is_empty() {
            return;
        }
        // El arco se apoya en la rasante de su línea y no en el terreno: las patas van sobre el
        // arcén, que es la superficie que el jugador ve bajo la línea.
        let meshes = crate::stage_dressing::build_arch_meshes(&dressing);
        for mut entry in meshes {
            let line_y = sample_3d_at_distance(samples, entry.distance_m).pos.y;
            for v in &mut entry.mesh.vertices {
                v.pos[1] = (line_y + f64::from(v.pos[1])) as f32;
            }
            self.insert_mesh(entry.anchor, entry.mesh, chunk_map);
        }

        // Hitos kilométricos, reloj y tienda se apoyan en el terreno de su propio pie. Lo que
        // cae sobre la calzada de una línea (los conos) va a la rasante: en un pueblo el terreno
        // no es ni el firme ni la acera y el cono quedaba flotando.
        let ground = |p: Point2| {
            for arch in &dressing.arches {
                let rel = Point2::new(p.x - arch.center.x, p.z - arch.center.z);
                let along = rel.dot(arch.forward);
                let lateral = rel.dot(arch.forward.perp());
                let half_width = f64::from(sample_3d_at_distance(samples, arch.distance_m).width_m) * 0.5;
                if along.abs() <= 10.0
                    && lateral.abs() <= half_width + crate::stage_dressing::CONE_OFFSET_M + 0.1
                {
                    return sample_3d_at_distance(samples, arch.distance_m + along).pos.y;
                }
            }
            terrain.sample_height(p.x, p.z)
        };
        for entry in crate::stage_dressing::build_stage_prop_meshes(
            &dressing,
            &ground,
            self.config.cell_size_m,
        ) {
            self.insert_mesh(entry.anchor, entry.mesh, chunk_map);
        }
    }

    /// Caja del terreno y caja de UV de la ortofoto: la primera manda en la rejilla de baldosas y
    /// la segunda normaliza las UV de todo lo que lleva el material de hierba.
    fn terrain_bounds(
        &self,
        graph: &RoadGraph,
        spatial_grid: &RoadSpatialGrid<'_>,
        is_corridor_mode: bool,
    ) -> Option<([f64; 4], [f64; 4])> {
        let mut min_x = f64::INFINITY;
        let mut max_x = f64::NEG_INFINITY;
        let mut min_z = f64::INFINITY;
        let mut max_z = f64::NEG_INFINITY;
        if is_corridor_mode && !spatial_grid.segments.is_empty() {
            for seg in spatial_grid.segments {
                for p in [seg.a, seg.b] {
                    min_x = min_x.min(p.x);
                    max_x = max_x.max(p.x);
                    min_z = min_z.min(p.z);
                    max_z = max_z.max(p.z);
                }
            }
        }
        if !min_x.is_finite() {
            for edge in &graph.edges {
                for p in &edge.points {
                    min_x = min_x.min(p.x);
                    max_x = max_x.max(p.x);
                    min_z = min_z.min(p.z);
                    max_z = max_z.max(p.z);
                }
            }
        }
        if !min_x.is_finite() {
            return None;
        }
        let pad = if is_corridor_mode {
            340.0_f64.max(self.config.terrain_padding_m)
        } else {
            self.config.terrain_padding_m.max(MIN_TERRAIN_MARGIN_M)
        };
        min_x -= pad;
        max_x += pad;
        min_z -= pad;
        max_z += pad;

        // `terrain_uv_bounds` solo normaliza las UV de la ortofoto: el terreno tiene que cubrir
        // todo el recorrido, aunque la foto se acabe antes. Recortar el terreno a la caja de la
        // foto dejaba sin suelo los kilómetros de carretera que salen de la caja pedida.
        let cs = self.config.cell_size_m.max(20.0);
        let cx0 = (min_x / cs).floor() as i32;
        let cx1 = (max_x / cs).floor() as i32;
        let cz0 = (min_z / cs).floor() as i32;
        let cz1 = (max_z / cs).floor() as i32;
        let uv = self.config.terrain_uv_bounds.unwrap_or([
            cx0 as f64 * cs,
            cz0 as f64 * cs,
            (cx1 + 1) as f64 * cs,
            (cz1 + 1) as f64 * cs,
        ]);
        Some(([min_x, min_z, max_x, max_z], uv))
    }

    #[allow(clippy::too_many_arguments)]
    fn emit_stitched_terrain(
        &self,
        graph: &RoadGraph,
        spatial_grid: &RoadSpatialGrid<'_>,
        platforms: &[PlatformSpec],
        bridge_grid: &RoadSpatialGrid<'_>,
        is_corridor_mode: bool,
        reach: &Reach,
        terrain: &dyn TerrainSampler,
        water: Option<&WaterPlan>,
        paved_areas: Option<&PavedAreaPlan>,
        chunk_map: &mut BTreeMap<(i32, i32), Vec<MeshData>>,
    ) {
        let Some(([min_x, min_z, max_x, max_z], [uv_min_x, uv_min_z, uv_max_x, uv_max_z])) =
            self.terrain_bounds(graph, spatial_grid, is_corridor_mode)
        else {
            return;
        };
        let cs = self.config.cell_size_m.max(20.0);
        let step = self.config.terrain_step_m.max(2.0);
        let dirt_tile = MeshMaterial::Dirt.uv_tile_m();
        let cx0 = (min_x / cs).floor() as i32;
        let cx1 = (max_x / cs).floor() as i32;
        let cz0 = (min_z / cs).floor() as i32;
        let cz1 = (max_z / cs).floor() as i32;
        let near_radius_m = if is_corridor_mode { 160.0 } else { 220.0 };
        let mut refine_levels = 0usize;
        let mut refine_step = step;
        while refine_step > 0.55 && refine_levels < 4 {
            refine_step *= 0.5;
            refine_levels += 1;
        }
        // El refinado solo pregunta por puntos a pocos metros de un borde de calzada, y sus
        // consultas solo tienen que alcanzar la vía más ancha que pase por ahí. La rejilla con la
        // que se muestrea la altura lleva decenas de metros de margen a cada lado para que una
        // celda valga por toda la franja, y recorrer esa lista varias veces por punto era la mayor
        // parte del coste del terreno.
        let near_grid = RoadSpatialGrid::new(spatial_grid.segments, 8.0, REFINE_GRID_PAD_M);
        // Qué paso le toca al suelo en cada punto: fino junto al arcén, medio por el talud y el
        // paso base lejos de la vía. El campo de distancias se construye una vez por escena.
        //
        // Las calles urbanas no entran: en el pueblo el suelo es la costura bajo la acera y el
        // empedrado y no se ve, y una retícula de calles cada quince metros afinaría el pueblo
        // entero dos niveles, que es multiplicar por dieciséis los vértices de un terreno que no
        // se mira.
        let grade = RoadDistanceField::new(
            [min_x, min_z, max_x, max_z],
            FIELD_CELL_M,
            spatial_grid
                .segments
                .iter()
                .filter(|seg| !seg.urban)
                .map(|seg| (seg.a.xz(), seg.b.xz(), seg.half_width)),
        );
        let grade_reach_m = GRADE_REACH_M + step;
        // Cada fila del terreno se malla a la vez que las demás: una baldosa decide su altura, su
        // corte y sus normales sin leer nada de la vecina, así que las filas no se esperan. Lo que
        // devuelve cada una se reparte después en el orden de siempre (fila a fila y, dentro de
        // una fila, de oeste a este), que es el que numera las mallas de cada casilla.
        let mesh_row = |cz: i32| -> Vec<((i32, i32), Vec<MeshData>)> {
            let mut out: Vec<((i32, i32), Vec<MeshData>)> = Vec::new();
            for cx in cx0..=cx1 {
                let x0 = cx as f64 * cs;
                let x1 = (cx + 1) as f64 * cs;
                let z0 = cz as f64 * cs;
                let z1 = (cz + 1) as f64 * cs;

                if is_corridor_mode
                    && !spatial_grid.segments.is_empty()
                    && !tile_near_road(x0, z0, x1, z1, 360.0, spatial_grid)
                {
                    continue;
                }
                // An open world with a requested area builds ground only where its full quality
                // reaches: the cells that touch the band, and the margin the core sews beside a
                // way. The rest of the box is the coarse ground of the rings, exactly as the
                // fields around a stage are. This is the set the surface core owns, so it has to
                // be the set every way its plan paves stays inside.
                if !is_corridor_mode
                    && reach.is_bounded()
                    && reach.box_distance_m([x0, z0, x1, z1])
                        > reach.full_m() + OPEN_WORLD_CORE_MARGIN_M
                {
                    continue;
                }

                // Una única malla por baldosa y un paso único en toda la escena: mezclar
                // resoluciones dejaba escalones y paredes verticales en el borde de cada
                // baldosa (vértices de una fila que no casan con los de al lado).
                let mut nx_sub = ((x1 - x0) / step).round().max(1.0) as usize;
                let mut nz_sub = ((z1 - z0) / step).round().max(1.0) as usize;
                let is_near_road = tile_near_road(x0, z0, x1, z1, near_radius_m, spatial_grid);
                // El suelo se afina hasta bastante más lejos de la vía que el radio con el que se
                // suavizan las lomas del borde de la caja: las bandas de resolución llegan a los
                // 200 m y una baldosa que solo los roza también tiene que partirlas.
                let graded = !is_near_road
                    && tile_near_road(x0, z0, x1, z1, grade_reach_m, spatial_grid);
                // A channel is a handful of metres wide and the road grid is coarser than that,
                // so a tile that touches water is split finer or the bed would be a single cell
                // deep and the banks a staircase.
                if water.is_some_and(|plan| plan.touches(x0, z0, x1, z1, WATER_REFINE_MARGIN_M)) {
                    let fine = (step / 3.0).max(WATER_MIN_STEP_M);
                    nx_sub = (((x1 - x0) / fine).ceil() as usize).clamp(1, WATER_MAX_SUBDIV);
                    nz_sub = (((z1 - z0) / fine).ceil() as usize).clamp(1, WATER_MAX_SUBDIV);
                }
                // A car park or a square is a slab with a hard border, and the terrain grid is
                // coarser than its own: a tile that carries one is split fine enough that no
                // terrain triangle spans across the edge and pokes through it.
                if paved_areas.is_some_and(|plan| plan.touches(x0, z0, x1, z1, PAVED_AREA_TERRAIN_SLACK_M)) {
                    let fine = (step / 2.0).max(PAVED_AREA_TERRAIN_STEP_M);
                    nx_sub = (((x1 - x0) / fine).ceil() as usize).clamp(nx_sub, WATER_MAX_SUBDIV);
                    nz_sub = (((z1 - z0) / fine).ceil() as usize).clamp(nz_sub, WATER_MAX_SUBDIV);
                }
                // La foto de una baldosa cercana a la carretera se pide por cuartos, así que el
                // número de pasos de cada eje tiene que ser múltiplo de los cuartos: el corte cae
                // entonces sobre una línea de vértices y ningún triángulo lo cruza. Redondear el
                // paso del mismo modo en todas las baldosas lo deja igual de uniforme que antes.
                let photo_slots = if spatial_grid.segments.is_empty()
                    || !tile_near_road(x0, z0, x1, z1, TERRAIN_PHOTO_SPLIT_RADIUS_M, spatial_grid)
                {
                    1
                } else {
                    TERRAIN_PHOTO_SLOTS_PER_AXIS
                };
                if photo_slots > 1 {
                    nx_sub = nx_sub.div_ceil(photo_slots) * photo_slots;
                    nz_sub = nz_sub.div_ceil(photo_slots) * photo_slots;
                }


                let dx = (x1 - x0) / nx_sub as f64;
                let dz = (z1 - z0) / nz_sub as f64;
                let cols = nx_sub + 1;
                let rows = nz_sub + 1;

                let sample_height_at = |x: f64, z: f64| -> f64 {
                    let scan = RoadScan::at(x, z, spatial_grid);
                    let h = stitched_terrain_height(
                        x,
                        z,
                        terrain,
                        spatial_grid,
                        &scan,
                        &self.config.verge,
                    );
                    let h = if is_near_road || is_corridor_mode {
                        h
                    } else {
                        // Smooth outskirt elevations subtly toward a local 24m average for clean horizons
                        let edge_d = (x - uv_min_x)
                            .min(uv_max_x - x)
                            .min(z - uv_min_z)
                            .min(uv_max_z - z);
                        let fade = (1.0 - edge_d / 120.0).clamp(0.15, 0.65);
                        let h_avg = 0.25
                            * (terrain.sample_height(x + 24.0, z)
                                + terrain.sample_height(x - 24.0, z)
                                + terrain.sample_height(x, z + 24.0)
                                + terrain.sample_height(x, z - 24.0));
                        h * (1.0 - fade) + h_avg * fade
                    };
                    let natural = terrain.sample_height(x, z);
                    let carved = |base: f64| match water {
                        Some(plan) => plan.carve(x, z, base),
                        None => base,
                    };
                    let carved_lakes = |base: f64| match water {
                        Some(plan) => plan.carve_lakes(x, z, base),
                        None => base,
                    };
                    let road_here = scan.surface;
                    // Una calzada que va a la altura del agua (no sobre un puente) es la orilla:
                    // ni la zanja ni el talud del cauce se meten en su terraplén, porque la cara
                    // del talud acabaría colgando sobre la excavación.
                    let road_at_water = road_here.is_some_and(|(road_y, dist, half_width)| {
                        dist <= half_width + SHOULDER_W + 12.0
                            && water
                                .and_then(|plan| plan.level_at(x, z))
                                .is_some_and(|level| road_y <= level + 1.0)
                    });
                    let mut final_h = match road_here {
                        Some((road_y, dist, half_width)) => {
                            let shoulder_edge = half_width + SHOULDER_W;
                            if dist <= shoulder_edge {
                                carved_lakes(road_y - 0.14)
                            } else if dist <= shoulder_edge + 0.3 {
                                carved_lakes(h.min(road_y - 0.05))
                            } else if road_at_water
                                || (h > natural + 0.12 && dist <= shoulder_edge + 10.0)
                            {
                                carved_lakes(h)
                            } else {
                                carved(h)
                            }
                        }
                        None => carved(h),
                    };
                    // Enforce platform clearance across all nearby roads so overlapping junction
                    // segments cannot raise terrain above another carriageway.
                    if let Some(ceiling) = scan.ceiling {
                        final_h = final_h.min(carved_lakes(ceiling));
                    }
                    // El arcén de la ruta principal también tapa cualquier calzada solapada:
                    // una vía que cruza por encima no debe levantar el terreno hasta su cota.
                    if let Some((cap_y, in_shoulder)) = scan.shoulder_cap {
                        let limit = if in_shoulder { cap_y - 0.14 } else { cap_y - 0.05 };
                        final_h = final_h.min(carved_lakes(limit));
                    }
                    // Y la plataforma de cruce manda: dentro de ella el terreno se estampa a su
                    // cota y en su borde se queda justo por debajo.
                    if let Some((plat_y, plat_dist)) = {
                        let r = platform_surface_at(x, z, platforms, SHOULDER_W + 0.5 * step);
                        r
                    } {
                        if plat_dist <= 0.0 {
                            final_h = carved_lakes(plat_y - 0.14);
                        } else if plat_dist <= SHOULDER_W {
                            final_h = final_h.min(carved_lakes(plat_y - 0.14));
                        } else {
                            final_h = final_h.min(carved_lakes(plat_y - 0.05));
                        }
                    }
                    // Bajo un tablero el terreno se queda por debajo del puente: el cauce pasa
                    // por el vano y no asoma hasta la calzada de arriba.
                    if let Some((bridge_y, b_dist, b_half_w)) = {
                        let r = surface_road_at(x, z, bridge_grid);
                        r
                    } {
                        if b_dist <= b_half_w + 0.8 {
                            final_h = final_h.min(bridge_y - 0.25);
                        }
                    }
                    // Y donde se dibuja agua, el lecho manda: la franja estampada por una vía
                    // pegada al río no puede dejar la lámina enterrada. Bajo una calzada que va a
                    // la altura del agua (no sobre un puente) no se cava: la zanja dejaría el
                    // talud del borde colgando sobre ella, y el agua tiene que quedarse por
                    // debajo del firme.
                    let under_road = road_here.is_some_and(|(road_y, dist, half_width)| {
                        dist <= half_width + SHOULDER_W + 0.5
                            && water
                                .and_then(|plan| plan.level_at(x, z))
                                .is_some_and(|level| road_y <= level + 1.0)
                    });
                    let final_h = match water {
                        Some(plan) if !under_road => plan.carve_bed(x, z, final_h),
                        _ => final_h,
                    };
                    // Un aparcamiento o una plaza manda igual que una plataforma de cruce: el
                    // terreno se queda por debajo de su losa para no asomar por ella.
                    let final_h = match paved_areas.and_then(|plan| plan.ground_ceiling_at(x, z)) {
                        Some(ceiling) => final_h.min(carved_lakes(ceiling)),
                        None => final_h,
                    };
                    final_h
                };

                let mut vx = Vec::with_capacity(cols * rows);
                let mut vz = Vec::with_capacity(cols * rows);
                for rz in 0..rows {
                    let z = z0 + rz as f64 * dz;
                    for rx in 0..cols {
                        vx.push(x0 + rx as f64 * dx);
                        vz.push(z);
                    }
                }
                // Punto por punto y sin mirar el de al lado: la altura de la rejilla se pide toda
                // a la vez. Cada punto escribe su casilla, así que la lista sale igual.
                let mut vy: Vec<f64> = vx
                    .par_iter()
                    .zip(vz.par_iter())
                    .map(|(&x, &z)| sample_height_at(x, z))
                    .collect();

                let mut tris: Vec<[u32; 3]> = Vec::with_capacity(2 * nx_sub * nz_sub);
                for rz in 0..nz_sub {
                    for rx in 0..nx_sub {
                        let i00 = (rz * cols + rx) as u32;
                        let i10 = (rz * cols + rx + 1) as u32;
                        let i01 = ((rz + 1) * cols + rx) as u32;
                        let i11 = ((rz + 1) * cols + rx + 1) as u32;
                        tris.push([i00, i01, i10]);
                        tris.push([i10, i01, i11]);
                    }
                }

                // Watertight local refinement of triangles whose interpolated surface actually
                // pokes above a road platform, preserving uniform resolution on normal tiles
                // and exact boundary conformity between neighboring tiles.
                if (is_near_road || graded) && !spatial_grid.segments.is_empty() {
                    let point_intrudes = |x: f64, y: f64, z: f64| -> bool {
                        road_surface_intruded(x, y, z, &near_grid)
                    };
                    for _pass in 0..refine_levels {
                        let mut splits: HashMap<(u32, u32), u32> = HashMap::new();
                        let to_split: Vec<(u32, u32)> = {
                            let is_border_edge = |a: u32, b: u32| -> bool {
                                let (ax, az) = (vx[a as usize], vz[a as usize]);
                                let (bx, bz) = (vx[b as usize], vz[b as usize]);
                                ((ax - bx).abs() < 1e-6
                                    && ((ax - x0).abs() < 1e-6 || (ax - x1).abs() < 1e-6))
                                    || ((az - bz).abs() < 1e-6
                                        && ((az - z0).abs() < 1e-6 || (az - z1).abs() < 1e-6))
                            };
                            let edge_intrudes = |a: u32, b: u32| -> bool {
                                for frac in [0.25_f64, 0.5, 0.75] {
                                    let x = vx[a as usize] + (vx[b as usize] - vx[a as usize]) * frac;
                                    let y = vy[a as usize] + (vy[b as usize] - vy[a as usize]) * frac;
                                    let z = vz[a as usize] + (vz[b as usize] - vz[a as usize]) * frac;
                                    if point_intrudes(x, y, z) {
                                        return true;
                                    }
                                }
                                false
                            };
                            // En la franja del talud la rejilla gruesa corta la esquina del
                            // perfil y la cara del talud acaba colgada sobre el terreno. Ahí la
                            // malla tiene que seguir la sección: si la cuerda de una arista se
                            // separa de `sample_height_at`, se parte.
                            let edge_strays = |a: u32, b: u32| -> bool {
                                let len2 = (vx[a as usize] - vx[b as usize]).squared()
                                    + (vz[a as usize] - vz[b as usize]).squared();
                                if len2 <= VERGE_MIN_EDGE_M * VERGE_MIN_EDGE_M {
                                    return false;
                                }
                                let mx = 0.5 * (vx[a as usize] + vx[b as usize]);
                                let mz = 0.5 * (vz[a as usize] + vz[b as usize]);
                                if road_edge_distance(mx, mz, &near_grid, VERGE_REFINE_REACH_M)
                                    .is_none()
                                {
                                    return false;
                                }
                                let chord = 0.5 * (vy[a as usize] + vy[b as usize]);
                                (sample_height_at(mx, mz) - chord).abs() > VERGE_REFINE_TOL_M
                            };
                            // El suelo se afina por bandas de distancia a la calzada, para que el
                            // arcén, la cuneta y el pie del talud tengan su forma. La decisión
                            // mira solo los dos extremos de la arista, así que las dos baldosas
                            // que la comparten la parten igual y no queda grieta entre ellas.
                            let edge_too_coarse = |a: u32, b: u32| -> bool {
                                let len2 = (vx[a as usize] - vx[b as usize]).squared()
                                    + (vz[a as usize] - vz[b as usize]).squared();
                                if len2 <= GRADE_MIN_EDGE_M * GRADE_MIN_EDGE_M {
                                    return false;
                                }
                                let mx = 0.5 * (vx[a as usize] + vx[b as usize]);
                                let mz = 0.5 * (vz[a as usize] + vz[b as usize]);
                                let limit = grade.target_step_m(mx, mz, step) * SPLIT_RATIO;
                                len2.sqrt() > limit
                            };
                            // Un triángulo decide sus aristas con sus propios vértices y con la
                            // altura del terreno, sin leer lo que decidió el de al lado: la pasada
                            // se reparte en trozos y las aristas salen en el orden de siempre, que
                            // es el que numera después los vértices nuevos.
                            let batches: Vec<Vec<(u32, u32)>> = tris
                                .par_chunks(REFINE_BATCH_TRIANGLES)
                                .map(|batch| {
                                    let mut to_split: Vec<(u32, u32)> = Vec::new();
                                    for &[i0, i1, i2] in batch {
                                        let cx_tri = (vx[i0 as usize] + vx[i1 as usize] + vx[i2 as usize]) / 3.0;
                                        let cy_tri = (vy[i0 as usize] + vy[i1 as usize] + vy[i2 as usize]) / 3.0;
                                        let cz_tri = (vz[i0 as usize] + vz[i1 as usize] + vz[i2 as usize]) / 3.0;
                                        let edges = [(i0, i1), (i1, i2), (i2, i0)];
                                        let mut intrudes = [false; 3];
                                        let mut strays = [false; 3];
                                        let mut coarse = [false; 3];
                                        for (k, (a, b)) in edges.iter().enumerate() {
                                            let low = vy[*a as usize].min(vy[*b as usize]);
                                            let high = vy[*a as usize].max(vy[*b as usize]);
                                            intrudes[k] = high - low > 0.55 && edge_intrudes(*a, *b);
                                            strays[k] = edge_strays(*a, *b);
                                            coarse[k] = edge_too_coarse(*a, *b);
                                        }
                                        let any_intrudes = intrudes.iter().any(|&v| v);
                                        if !(any_intrudes
                                            || coarse.iter().any(|&v| v)
                                            || strays.iter().any(|&v| v)
                                            || point_intrudes(cx_tri, cy_tri, cz_tri))
                                        {
                                            continue;
                                        }
                                        for (k, (a, b)) in edges.into_iter().enumerate() {
                                            let len2 = (vx[a as usize] - vx[b as usize]).squared()
                                                + (vz[a as usize] - vz[b as usize]).squared();
                                            let fine = intrudes[k] || strays[k] || coarse[k];
                                            let min_edge = if strays[k] {
                                                VERGE_MIN_EDGE_M
                                            } else if coarse[k] {
                                                GRADE_MIN_EDGE_M
                                            } else {
                                                1.0
                                            };
                                            // El talud solo pide finura a lo ancho: las aristas que van a
                                            // lo largo de la vía no se parten por eso, y la rejilla queda
                                            // estirada como la sección, no cuadriculada.
                                            if len2 > min_edge * min_edge
                                                && (fine || (any_intrudes && !is_border_edge(a, b)))
                                            {
                                                let key = if a < b { (a, b) } else { (b, a) };
                                                to_split.push(key);
                                            }
                                        }
                                    }
                                    to_split
                                })
                                .collect();
                            batches.into_iter().flatten().collect()
                        };
                        if to_split.is_empty() {
                            break;
                        }
                        for key in to_split {
                            splits.entry(key).or_insert_with(|| {
                                let (a, b) = key;
                                let mx = 0.5 * (vx[a as usize] + vx[b as usize]);
                                let mz = 0.5 * (vz[a as usize] + vz[b as usize]);
                                let my = sample_height_at(mx, mz);
                                let idx = vx.len() as u32;
                                vx.push(mx);
                                vz.push(mz);
                                vy.push(my);
                                idx
                            });
                        }
                        let mut next_tris = Vec::with_capacity(tris.len() + splits.len() * 2);
                        let get_mid = |a: u32, b: u32| -> Option<u32> {
                            let key = if a < b { (a, b) } else { (b, a) };
                            splits.get(&key).copied()
                        };
                        for [a, b, c] in tris {
                            let mab = get_mid(a, b);
                            let mbc = get_mid(b, c);
                            let mca = get_mid(c, a);
                            match (mab, mbc, mca) {
                                (None, None, None) => next_tris.push([a, b, c]),
                                (Some(m), None, None) => {
                                    next_tris.push([a, m, c]);
                                    next_tris.push([m, b, c]);
                                }
                                (None, Some(m), None) => {
                                    next_tris.push([a, b, m]);
                                    next_tris.push([a, m, c]);
                                }
                                (None, None, Some(m)) => {
                                    next_tris.push([a, b, m]);
                                    next_tris.push([m, b, c]);
                                }
                                (Some(m0), Some(m1), None) => {
                                    next_tris.push([a, m0, c]);
                                    next_tris.push([m0, b, m1]);
                                    next_tris.push([m0, m1, c]);
                                }
                                (None, Some(m1), Some(m2)) => {
                                    next_tris.push([a, b, m2]);
                                    next_tris.push([b, m1, m2]);
                                    next_tris.push([m2, m1, c]);
                                }
                                (Some(m0), None, Some(m2)) => {
                                    next_tris.push([a, m0, m2]);
                                    next_tris.push([m0, b, c]);
                                    next_tris.push([m0, c, m2]);
                                }
                                (Some(m0), Some(m1), Some(m2)) => {
                                    next_tris.push([a, m0, m2]);
                                    next_tris.push([m0, b, m1]);
                                    next_tris.push([m2, m1, c]);
                                    next_tris.push([m0, m1, m2]);
                                }
                            }
                        }
                        tris = next_tris;
                    }
                }
                // Compute smooth normals: grid vertices use grid neighbors; refined vertices use
                // finite differences from `sample_height_at` so adjacent tiles agree on boundaries.
                // The vertex on its own decides its normal, so the pass runs over the whole grid at
                // once; the results keep the index of their vertex.
                let normals: Vec<[f32; 3]> = (0..vx.len())
                    .into_par_iter()
                    .map(|i| {
                        let (nx_val, nz_val) = if i < cols * rows {
                            let rz = i / cols;
                            let rx = i % cols;
                            let h = vy[i];
                            let h_l = if rx > 0 { vy[rz * cols + rx - 1] } else { h };
                            let h_r = if rx + 1 < cols { vy[rz * cols + rx + 1] } else { h };
                            let h_d = if rz > 0 { vy[(rz - 1) * cols + rx] } else { h };
                            let h_u = if rz + 1 < rows { vy[(rz + 1) * cols + rx] } else { h };
                            (
                                (h_l - h_r) / (2.0 * dx.max(0.5)),
                                (h_d - h_u) / (2.0 * dz.max(0.5)),
                            )
                        } else {
                            let x = vx[i];
                            let z = vz[i];
                            let eps = 0.75;
                            let h_l = sample_height_at(x - eps, z);
                            let h_r = sample_height_at(x + eps, z);
                            let h_d = sample_height_at(x, z - eps);
                            let h_u = sample_height_at(x, z + eps);
                            ((h_l - h_r) / (2.0 * eps), (h_d - h_u) / (2.0 * eps))
                        };
                        let nlen = (nx_val * nx_val + 1.0 + nz_val * nz_val).sqrt();
                        [
                            (nx_val / nlen) as f32,
                            (1.0 / nlen) as f32,
                            (nz_val / nlen) as f32,
                        ]
                    })
                    .collect();
                let mut mesh = MeshData::new(
                    format!("1GRASS_tile_{cx}_{cz}"),
                    "grass",
                    SurfaceKind::Grass,
                    MeshMaterial::Grass,
                    true,
                );
                // Cara casi vertical del terreno: material de tierra, pero sigue siendo la
                // superficie del monte, así que conserva su prefijo físico (`1GRASS`).
                let mut slope_mesh = MeshData::new(
                    format!("1GRASS_slope_tile_{cx}_{cz}"),
                    "dirt",
                    SurfaceKind::Grass,
                    MeshMaterial::Dirt,
                    true,
                );

                let mut grass_remap: Vec<u32> = vec![u32::MAX; vx.len()];
                for [i0, i1, i2] in tris {
                    let p0 = [vx[i0 as usize], vy[i0 as usize], vz[i0 as usize]];
                    let p1 = [vx[i1 as usize], vy[i1 as usize], vz[i1 as usize]];
                    let p2 = [vx[i2 as usize], vy[i2 as usize], vz[i2 as usize]];
                    let ux = p1[0] - p0[0];
                    let uy = p1[1] - p0[1];
                    let uz = p1[2] - p0[2];
                    let wx = p2[0] - p0[0];
                    let wy = p2[1] - p0[1];
                    let wz = p2[2] - p0[2];
                    let fnx = uy * wz - uz * wy;
                    let fny = uz * wx - ux * wz;
                    let fnz = ux * wy - uy * wx;
                    let flen = (fnx * fnx + fny * fny + fnz * fnz).sqrt();
                    let face_ny = if flen > 1e-9 { fny.abs() / flen } else { 1.0 };

                    if face_ny < 0.70 {
                        // Steep cliff/cut face: map with orthonormal in-plane UVs to prevent
                        // vertical stretching of the top-down orthophoto.
                        let nx = fnx / flen;
                        let ny = fny / flen;
                        let nz = fnz / flen;
                        let horiz = nx.hypot(nz).max(1e-9);
                        let th = [-nz / horiz, 0.0, nx / horiz];
                        let tu = [-nx * ny / horiz, horiz, -nz * ny / horiz];
                        let slope_vert = |p: [f64; 3], idx: u32| -> Vertex {
                            let u = (p[0] * th[0] + p[2] * th[2]) / f64::from(dirt_tile);
                            let v = (p[0] * tu[0] + p[1] * tu[1] + p[2] * tu[2])
                                / f64::from(dirt_tile);
                            Vertex {
                                pos: [p[0] as f32, p[1] as f32, p[2] as f32],
                                normal: normals[idx as usize],
                                uv: [u as f32, v as f32],
                            }
                        };
                        slope_mesh.push_tri(
                            slope_vert(p0, i0),
                            slope_vert(p1, i1),
                            slope_vert(p2, i2),
                        );
                    } else {
                        for idx in [i0, i1, i2] {
                            let u_idx = idx as usize;
                            let mapped = if grass_remap[u_idx] != u32::MAX {
                                grass_remap[u_idx]
                            } else {
                                let new_i = mesh.vertices.len() as u32;
                                mesh.vertices.push(Vertex {
                                    pos: [vx[u_idx] as f32, vy[u_idx] as f32, vz[u_idx] as f32],
                                    normal: normals[u_idx],
                                    uv: terrain_uv([x0, z0, x1, z1], vx[u_idx], vz[u_idx]),
                                });
                                grass_remap[u_idx] = new_i;
                                new_i
                            };
                            mesh.indices.push(mapped);
                        }
                    }
                }

                if !mesh.is_empty() {
                    let pieces = if photo_slots > 1 {
                        Self::split_terrain_tile_for_photo(&mesh, [x0, z0, x1, z1], photo_slots)
                    } else {
                        vec![mesh]
                    };
                    out.push(((cx, cz), pieces));
                }
                if !slope_mesh.is_empty() {
                    out.push(((cx, cz), vec![slope_mesh]));
                }
            }
            out
        };
        let rows: Vec<Vec<((i32, i32), Vec<MeshData>)>> = (cz0..=cz1)
            .into_par_iter()
            .map(mesh_row)
            .collect();
        for row in rows {
            for (cell, meshes) in row {
                chunk_map.entry(cell).or_default().extend(meshes);
            }
        }
    }

/// Partes de una baldosa de terreno, una por casilla de la foto, con los mismos triángulos y la
/// UV de cada trozo normalizada a su propia caja.
///
/// El número de pasos de la rejilla de la baldosa es múltiplo de `slots` (ver `nx_sub` en
/// [`MeshGenerator::emit_stitched_terrain`]), así que ninguna casilla corta un triángulo: cada
/// triángulo cae entero en la casilla de su centroide y su UV va de 0 a 1 dentro de ella, que es
/// lo que espera el material de la foto (`terrain_r3c4_s1_0`).
fn split_terrain_tile_for_photo(
    mesh: &MeshData,
    bounds: [f64; 4],
    slots: usize,
) -> Vec<MeshData> {
    let slots = slots.max(1);
    let [x0, z0, x1, z1] = bounds;
    let slot_x = (x1 - x0) / slots as f64;
    let slot_z = (z1 - z0) / slots as f64;
    let mut pieces: Vec<MeshData> = Vec::with_capacity(slots * slots);
    for sub_y in 0..slots {
        for sub_x in 0..slots {
            pieces.push(MeshData::new(
                format!("{}_s{sub_x}_{sub_y}", mesh.name),
                mesh.material.clone(),
                mesh.surface_kind,
                mesh.mesh_material,
                mesh.is_physics,
            ));
        }
    }
    // Vertex of the original mesh to vertex of the piece, one table per piece: a border vertex is
    // copied into the pieces on both sides of the cut so each of them keeps a closed UV square.
    let mut remaps: Vec<Vec<u32>> = vec![vec![u32::MAX; mesh.vertices.len()]; pieces.len()];
    for triangle in mesh.indices.as_chunks::<3>().0 {
        let centre_x = triangle
            .iter()
            .map(|&index| f64::from(mesh.vertices[index as usize].pos[0]))
            .sum::<f64>()
            / 3.0;
        let centre_z = triangle
            .iter()
            .map(|&index| f64::from(mesh.vertices[index as usize].pos[2]))
            .sum::<f64>()
            / 3.0;
        let sub_x = (((centre_x - x0) / slot_x).floor() as i64).clamp(0, slots as i64 - 1) as usize;
        let sub_y = (((centre_z - z0) / slot_z).floor() as i64).clamp(0, slots as i64 - 1) as usize;
        let piece = sub_y * slots + sub_x;
        let uv_box = [
            x0 + sub_x as f64 * slot_x,
            z0 + sub_y as f64 * slot_z,
            x0 + (sub_x + 1) as f64 * slot_x,
            z0 + (sub_y + 1) as f64 * slot_z,
        ];
        let target = &mut pieces[piece];
        let remap = &mut remaps[piece];
        for &index in triangle {
            let vertex = mesh.vertices[index as usize];
            let new_index = if remap[index as usize] != u32::MAX {
                remap[index as usize]
            } else {
                let new_index = target.vertices.len() as u32;
                target.vertices.push(Vertex {
                    pos: vertex.pos,
                    normal: vertex.normal,
                    uv: terrain_uv(
                        uv_box,
                        f64::from(vertex.pos[0]),
                        f64::from(vertex.pos[2]),
                    ),
                });
                remap[index as usize] = new_index;
                new_index
            };
            target.indices.push(new_index);
        }
    }
    pieces.retain(|piece| !piece.is_empty());
    pieces
}

/// Celdas cuya loseta de terreno se partió en cuartos para la foto: su nombre lleva el cuarto
/// (`1GRASS_tile_3_4_s1_0`).
fn photo_cut_cells(chunk_map: &BTreeMap<(i32, i32), Vec<MeshData>>) -> BTreeSet<(i32, i32)> {
    let mut cut = BTreeSet::new();
    for meshes in chunk_map.values() {
        for mesh in meshes {
            if let Some(rest) = mesh.name.strip_prefix("1GRASS_tile_") {
                if rest.contains("_s") {
                    if let Some((cx, cz)) = Self::parse_tile_cell(rest) {
                        cut.insert((cx, cz));
                    }
                }
            }
        }
    }
    cut
}

/// `3_4` → `(3, 4)`, the cell a tile name names before any `_s` slot suffix.
fn parse_tile_cell(rest: &str) -> Option<(i32, i32)> {
    let cell = match rest.find("_s") {
        Some(at) => &rest[..at],
        None => rest,
    };
    let mut parts = cell.split('_');
    let cx = parts.next()?.parse().ok()?;
    let cz = parts.next()?.parse().ok()?;
    Some((cx, cz))
}

/// Las superficies que llevan el nombre de la baldosa entera (la banda de un cauce, que se pinta
/// con la foto de su celda) siguen el corte de la loseta: se parten en los mismos cuartos, con la
/// UV de cada trozo normalizada a su caja, para que el material de su cuarto las encuentre.
fn split_whole_cell_tiles(chunk_map: &mut BTreeMap<(i32, i32), Vec<MeshData>>, cell_size_m: f64) {
    let cut = Self::photo_cut_cells(chunk_map);
    if cut.is_empty() {
        return;
    }
    let cs = cell_size_m.max(1.0);
    let old = std::mem::take(chunk_map);
    let mut out: BTreeMap<(i32, i32), Vec<MeshData>> = BTreeMap::new();
    for (anchor, meshes) in old {
        for mesh in meshes {
            let whole_cell = mesh
                .name
                .strip_prefix("1GRASS_tile_")
                .filter(|rest| !rest.contains("_s"))
                .and_then(Self::parse_tile_cell);
            match whole_cell.filter(|cell| cut.contains(cell)) {
                Some((cx, cz)) => {
                    let x0 = f64::from(cx) * cs;
                    let z0 = f64::from(cz) * cs;
                    let pieces = MeshGenerator::split_terrain_tile_for_photo(
                        &mesh,
                        [x0, z0, x0 + cs, z0 + cs],
                        TERRAIN_PHOTO_SLOTS_PER_AXIS,
                    );
                    out.entry(anchor).or_default().extend(pieces);
                }
                None => out.entry(anchor).or_default().push(mesh),
            }
        }
    }
    *chunk_map = out;
}

/// Reparte cada malla de hierba entre las losetas que toca.
///
/// Las losetas de terreno ya nacen con su propia UV, pero los taludes, cunetas y arcenes se
/// generan de una pieza por tramo de vía. Se parten por triángulos (los de una misma celda
/// comparten material y textura) y cada trozo recibe la UV de su loseta, de 0 a 1. Así todas las
/// superficies de hierba cercanas a la carretera usan la ortofoto nítida de la baldosa.
fn retile_grass_meshes(chunk_map: &mut BTreeMap<(i32, i32), Vec<MeshData>>, cell_size_m: f64) {
    let cs = cell_size_m.max(1.0);
    let cut = Self::photo_cut_cells(chunk_map);
    let old = std::mem::take(chunk_map);
    let mut retiled: BTreeMap<(i32, i32), Vec<MeshData>> = BTreeMap::new();
    for (anchor, meshes) in old {
        for mesh in meshes {
            if mesh.mesh_material != MeshMaterial::Grass
                || mesh.name.starts_with("1GRASS_tile_")
            {
                retiled.entry(anchor).or_default().push(mesh);
                continue;
            }
            let mut cells: BTreeMap<(i32, i32, u8, u8), GrassTilePiece> = BTreeMap::new();
            for triangle in mesh.indices.as_chunks::<3>().0 {
                let centre_x = triangle
                    .iter()
                    .map(|&index| mesh.vertices[index as usize].pos[0] as f64)
                    .sum::<f64>()
                    / 3.0;
                let centre_z = triangle
                    .iter()
                    .map(|&index| mesh.vertices[index as usize].pos[2] as f64)
                    .sum::<f64>()
                    / 3.0;
                let cell = (
                    (centre_x / cs).floor() as i32,
                    (centre_z / cs).floor() as i32,
                );
                let split = if cut.contains(&cell) {
                    TERRAIN_PHOTO_SLOTS_PER_AXIS as u8
                } else {
                    1
                };
                let slot_m = cs / f64::from(split);
                let x0 = f64::from(cell.0) * cs;
                let z0 = f64::from(cell.1) * cs;
                let (sub_x, sub_y) = if split > 1 {
                    (
                        (((centre_x - x0) / slot_m).floor() as i64).clamp(0, i64::from(split) - 1)
                            as u8,
                        (((centre_z - z0) / slot_m).floor() as i64).clamp(0, i64::from(split) - 1)
                            as u8,
                    )
                } else {
                    (0, 0)
                };
                let slot_x0 = x0 + f64::from(sub_x) * slot_m;
                let slot_z0 = z0 + f64::from(sub_y) * slot_m;
                let uv_box = [slot_x0, slot_z0, slot_x0 + slot_m, slot_z0 + slot_m];
                let (target, seen) = cells.entry((cell.0, cell.1, sub_x, sub_y)).or_insert_with(
                    || {
                        let suffix = if split > 1 {
                            format!("_s{sub_x}_{sub_y}")
                        } else {
                            String::new()
                        };
                        (
                            MeshData::new(
                                format!(
                                    "{}__tile_{}_{}{}",
                                    mesh.name, cell.0, cell.1, suffix
                                ),
                                mesh.material.clone(),
                                mesh.surface_kind,
                                MeshMaterial::Grass,
                                mesh.is_physics,
                            ),
                            std::collections::HashMap::new(),
                        )
                    },
                );
                for &index in triangle {
                    let vertex = mesh.vertices[index as usize];
                    let key = [
                        vertex.pos[0].to_bits(),
                        vertex.pos[1].to_bits(),
                        vertex.pos[2].to_bits(),
                        vertex.normal[0].to_bits(),
                        vertex.normal[1].to_bits(),
                        vertex.normal[2].to_bits(),
                    ];
                    let new_index = if let Some(&existing) = seen.get(&key) {
                        existing
                    } else {
                        let index = target.vertices.len() as u32;
                        target.vertices.push(Vertex {
                            pos: vertex.pos,
                            normal: vertex.normal,
                            uv: terrain_uv(
                                uv_box,
                                f64::from(vertex.pos[0]),
                                f64::from(vertex.pos[2]),
                            ),
                        });
                        seen.insert(key, index);
                        index
                    };
                    target.indices.push(new_index);
                }
            }
            for ((cell_x, cell_z, _sub_x, _sub_y), (piece, _)) in cells {
                if !piece.indices.is_empty() {
                    retiled.entry((cell_x, cell_z)).or_default().push(piece);
                }
            }
        }
    }
    *chunk_map = retiled;
}

/// Mete las láminas de agua en los chunks que ya tienen terreno: la lámina es solo dibujo y
/// no debe crear un trozo de escena suelto donde no hay suelo.
fn emit_water_sheets(
        &self,
        plan: &WaterPlan,
        chunk_map: &mut BTreeMap<(i32, i32), Vec<MeshData>>,
    ) {
        for (cell, mesh) in plan.sheets(self.config.cell_size_m) {
            if let Some(meshes) = chunk_map.get_mut(&cell) {
                meshes.push(mesh);
            }
        }
    }
}

/// Mete en la escena el hormigón y la lámina de las acequias.
///
/// El canal no crea terreno: si la celda todavía no tiene trozo de escena se crea vacío, porque la
/// acequia puede ir por el borde de una loseta de terreno sin malla propia.
fn emit_ditch_channels(
    plan: &WaterPlan,
    cell_size_m: f64,
    chunk_map: &mut BTreeMap<(i32, i32), Vec<MeshData>>,
) {
    for (cell, mesh) in plan.ditch_meshes(cell_size_m) {
        chunk_map.entry(cell).or_default().push(mesh);
    }
    for (cell, mesh) in plan.ditch_sheets(cell_size_m) {
        chunk_map.entry(cell).or_default().push(mesh);
    }
}

/// World-space rectangle of a building wall face that faces a nearby road.
///
/// Exposed so downstream features (such as shopfront signs) can anchor onto street-facing
/// facades without re-implementing polygon winding, slope ground estimation, or road lookup.
#[derive(Debug, Clone, PartialEq)]
pub struct StreetFacingFacade {
    pub building_id: u64,
    /// Ground-level start and end corners in local `(x, z)` meters (CCW building winding).
    pub start_xz: Point2,
    pub end_xz: Point2,
    /// Unit outward horizontal normal in `(x, z)`.
    pub outward_normal: Point2,
    /// Horizontal length of the wall face in meters.
    pub width_m: f64,
    /// Estimated ground elevation at the base of the building in local meters.
    pub ground_y: f64,
    /// Wall height above `ground_y` to the eaves in meters.
    pub height_m: f64,
    /// Distance from the midpoint of this wall to the nearest carriageway edge in meters.
    pub street_distance_m: f64,
}

/// Returns the street-facing wall rectangles of `building` ordered by proximity to the
/// nearest road segment (keeping faces within `max_distance_m`).
pub fn building_street_facades(
    building: &BuildingInput,
    roads: &[RoadInput],
    terrain: &dyn TerrainSampler,
    max_distance_m: f64,
) -> Vec<StreetFacingFacade> {
    let prep = prepare_building(building, terrain);
    if prep.poly.len() < 3 {
        return Vec::new();
    }
    let mut segs = Vec::new();
    for r in roads {
        if !r.kind.is_drivable() || r.points.len() < 2 {
            continue;
        }
        let hw = r.effective_width_m() as f64 * 0.5;
        for w in r.points.windows(2) {
            let (a, b) = (
                Point3::new(w[0].x, 0.0, w[0].z),
                Point3::new(w[1].x, 0.0, w[1].z),
            );
            segs.push(SurfaceRoadSegment {
                a,
                b,
                half_width: hw,
                edge_idx: 0,
                bank_rad: 0.0,
                oneway: r.oneway,
                urban: r.kind.is_urban(),
                class: road_class(r.kind),
                priority: give_way_rank(r.kind),
                is_main: false,
                is_asphalt: r.surface == RoadSurfaceType::Asphalt,
                dir: b.xz().sub(a.xz()).normalized(),
            });
        }
    }
    let grid = RoadSpatialGrid::new(&segs, 25.0, max_distance_m + 10.0);
    street_facades_from_grid(building, &prep, &grid, max_distance_m)
}

#[derive(Debug, Clone)]
struct PreparedBuilding {
    poly: Vec<Point2>,
    min_h: f64,
    ground_y: f64,
    roof_y: f64,
    base_y: f64,
    centroid: Point2,
    min_x: f64,
    max_x: f64,
    min_z: f64,
    max_z: f64,
    perim: f64,
    area: f64,
}

/// The route's carriageway as drawn; `covered` also counts bridges and tunnels, which a house
/// may stand under or over.
fn route_keep_out(samples: &[Sample3D], covered: bool) -> crate::route_keepout::RouteKeepOut {
    let mut route = crate::route_keepout::RouteKeepOut::default();
    for w in samples.windows(2) {
        if covered || !(w[0].is_bridge || w[0].is_tunnel) {
            let width = w[0].width_m.max(w[1].width_m);
            // Houses are only kept off the lanes: where a junction or a parking bay widens the
            // way, moving a whole house back would leave a hole in the street.
            let width = if covered { width } else { width.min(BUILDING_ROUTE_WIDTH_MAX_M) };
            route.push(w[0].pos.xz(), w[1].pos.xz(), width);
        }
    }
    route
}

/// Widest strip of the route a house is moved off (m): the lane the car takes, not the whole
/// way. A house mapped tight against a village street stays where the map has it.
const BUILDING_ROUTE_WIDTH_MAX_M: f32 = 3.4;

/// Height between the road and the ground under a pile of bales past which there is no verge to
/// stand it on (m).
const BALE_MAX_DROP_M: f64 = 0.8;

/// What a house keeps between its walls and the carriageway of the route, eaves included (m).
const BUILDING_ROUTE_CLEARANCE_M: f64 = 0.3;

impl PreparedBuilding {
    /// Pulls the footprint off the route, or empties it when it cannot be saved.
    fn keep_off(&mut self, route: &crate::route_keepout::RouteKeepOut) {
        if self.poly.len() < 3 {
            return;
        }
        let reach = BUILDING_ROUTE_CLEARANCE_M + 8.0;
        if route.clearance(self.centroid)
            > reach + (self.max_x - self.min_x).hypot(self.max_z - self.min_z)
        {
            return;
        }
        let Some(poly) = route.push_footprint_back(&self.poly, BUILDING_ROUTE_CLEARANCE_M) else {
            self.poly.clear();
            return;
        };
        if poly == self.poly {
            return;
        }
        let n = poly.len();
        self.perim = (0..n).map(|i| poly[i].dist(poly[(i + 1) % n])).sum();
        self.area = signed_area_xz(&poly).abs();
        self.min_x = poly.iter().map(|p| p.x).fold(f64::INFINITY, f64::min);
        self.max_x = poly.iter().map(|p| p.x).fold(f64::NEG_INFINITY, f64::max);
        self.min_z = poly.iter().map(|p| p.z).fold(f64::INFINITY, f64::min);
        self.max_z = poly.iter().map(|p| p.z).fold(f64::NEG_INFINITY, f64::max);
        self.poly = poly;
    }
}

/// The houses as the cover sees them.
fn building_cover(prepared: &[PreparedBuilding]) -> crate::building_cover::Cover<'_> {
    crate::building_cover::Cover::new(
        prepared
            .iter()
            .map(|p| crate::building_cover::Block { poly: &p.poly, roof_y: p.roof_y })
            .collect(),
    )
}

/// Level of the ground just outside a wall at `at`: the street where one runs beside it, else the
/// terrain. A road far above or below the terrain (a bridge, a cutting) is not its ground.
fn street_level(at: Point2, grid: &RoadSpatialGrid<'_>, terrain: &dyn TerrainSampler) -> f64 {
    let ground = terrain.sample_height(at.x, at.z);
    let mut best: Option<(f64, f64)> = None;
    for &seg_idx in grid.candidates_at(at.x, at.z) {
        let seg = &grid.segments[seg_idx as usize];
        let (d, t, _) = closest_point_on_segment(at, seg.a.xz(), seg.b.xz());
        let gap = d - seg.half_width;
        let y = seg.a.y + (seg.b.y - seg.a.y) * t + 0.05;
        if gap <= STREET_FRONT_M && (-6.0..=3.0).contains(&(y - ground))
            && best.is_none_or(|(g, _)| gap < g)
        {
            best = Some((gap, y));
        }
    }
    best.map_or(ground, |(_, y)| y)
}

/// A wall this close to a carriageway fronts that street (m).
const STREET_FRONT_M: f64 = 5.0;

/// Seats a house on the level of the streets its walls front.
fn seat_building_on_street(
    b: &BuildingInput,
    prep: &mut PreparedBuilding,
    grid: &RoadSpatialGrid<'_>,
    terrain: &dyn TerrainSampler,
) {
    if prep.poly.len() < 3 {
        return;
    }
    let mut levels = Vec::new();
    for face in street_facades_from_grid(b, prep, grid, STREET_FRONT_M) {
        for t in [0.1, 0.5, 0.9] {
            let at = face.start_xz.lerp(face.end_xz, t) + face.outward_normal.scale(0.4);
            levels.push(street_level(at, grid, terrain));
        }
    }
    let height = f64::from(b.effective_height_m());
    let hill_y = highest_ground(prep, terrain);
    if let Some(seat) = crate::street_front::seat_on_street(&levels, hill_y, height) {
        prep.ground_y = seat.ground_y;
        prep.roof_y = seat.roof_y;
        prep.base_y = prep.min_h.min(seat.ground_y) - 0.6;
    } else if hill_y.is_finite() {
        // Away from any street the house keeps its seat, but the hill stays under its roof too.
        prep.roof_y = prep.roof_y.max(hill_y + crate::street_front::OVER_HILL_M);
    }
}

/// Highest terrain inside the footprint, looked at every few metres.
fn highest_ground(prep: &PreparedBuilding, terrain: &dyn TerrainSampler) -> f64 {
    const STEP_M: f64 = 3.0;
    let across = ((prep.max_x - prep.min_x) / STEP_M).ceil().max(1.0) as usize;
    let along = ((prep.max_z - prep.min_z) / STEP_M).ceil().max(1.0) as usize;
    let mut top = prep
        .poly
        .iter()
        .map(|p| terrain.sample_height(p.x, p.z))
        .fold(f64::NEG_INFINITY, f64::max);
    for i in 0..=across {
        for j in 0..=along {
            let x = prep.min_x + (prep.max_x - prep.min_x) * i as f64 / across as f64;
            let z = prep.min_z + (prep.max_z - prep.min_z) * j as f64 / along as f64;
            if crate::building_cover::inside(&prep.poly, Point2::new(x, z)) {
                top = top.max(terrain.sample_height(x, z));
            }
        }
    }
    top
}

fn prepare_building(b: &BuildingInput, terrain: &dyn TerrainSampler) -> PreparedBuilding {
    let mut poly = simplify_building_poly(&b.polygon);
    if poly.len() < 3 {
        return PreparedBuilding {
            poly: Vec::new(),
            min_h: 0.0,
            ground_y: 0.0,
            roof_y: 0.0,
            base_y: 0.0,
            centroid: Point2::new(0.0, 0.0),
            min_x: 0.0,
            max_x: 0.0,
            min_z: 0.0,
            max_z: 0.0,
            perim: 0.0,
            area: 0.0,
        };
    }
    if signed_area_xz(&poly) < 0.0 {
        poly.reverse();
    }
    let mut min_h = f64::INFINITY;
    let mut max_h = f64::NEG_INFINITY;
    let mut cx = 0.0;
    let mut cz = 0.0;
    let mut min_x = f64::INFINITY;
    let mut max_x = f64::NEG_INFINITY;
    let mut min_z = f64::INFINITY;
    let mut max_z = f64::NEG_INFINITY;
    for p in &poly {
        let h = terrain.sample_height(p.x, p.z);
        min_h = min_h.min(h);
        max_h = max_h.max(h);
        cx += p.x;
        cz += p.z;
        min_x = min_x.min(p.x);
        max_x = max_x.max(p.x);
        min_z = min_z.min(p.z);
        max_z = max_z.max(p.z);
    }
    let n = poly.len();
    let centroid = Point2::new(cx / n as f64, cz / n as f64);
    let ground_y = 0.7 * min_h + 0.3 * max_h;
    let roof_y = ground_y + (b.effective_height_m() as f64);
    let base_y = min_h - 0.6;
    let perim: f64 = (0..n).map(|i| poly[i].dist(poly[(i + 1) % n])).sum();
    let area = signed_area_xz(&poly).abs();
    PreparedBuilding {
        poly,
        min_h,
        ground_y,
        roof_y,
        base_y,
        centroid,
        min_x,
        max_x,
        min_z,
        max_z,
        perim,
        area,
    }
}

fn simplify_building_poly(raw: &[Point2]) -> Vec<Point2> {
    let mut poly = raw.to_vec();
    if poly.len() >= 2 && poly.first().unwrap().dist(*poly.last().unwrap()) < 1e-3 {
        poly.pop();
    }
    if poly.len() <= 4 {
        return poly;
    }
    let mut out = Vec::with_capacity(poly.len());
    let n = poly.len();
    for i in 0..n {
        let prev = poly[(i + n - 1) % n];
        let curr = poly[i];
        let next = poly[(i + 1) % n];
        let seg_len = prev.dist(next);
        if seg_len < 1e-4 {
            continue;
        }
        let perp = (next - prev).cross(curr - prev).abs() / seg_len;
        let on_seg = (curr - prev).dot(next - prev) > 0.0 && (curr - next).dot(prev - next) > 0.0;
        if on_seg && perp < 0.12 && poly.len() - (i - out.len()) >= 4 {
            continue;
        }
        out.push(curr);
    }
    if out.len() >= 3 {
        out
    } else {
        poly
    }
}

/// Detects edges shared or touching a neighbouring building (`medianeras`) so they stay windowless.
fn detect_party_walls(prepared: &[PreparedBuilding]) -> Vec<Vec<bool>> {
    let mut result: Vec<Vec<bool>> = prepared.iter().map(|p| vec![false; p.poly.len()]).collect();
    for i in 0..prepared.len() {
        let pi = &prepared[i];
        if pi.poly.len() < 3 {
            continue;
        }
        for j in (i + 1)..prepared.len() {
            let pj = &prepared[j];
            if pj.poly.len() < 3 {
                continue;
            }
            if pi.max_x + 0.6 < pj.min_x
                || pj.max_x + 0.6 < pi.min_x
                || pi.max_z + 0.6 < pj.min_z
                || pj.max_z + 0.6 < pi.min_z
            {
                continue;
            }
            for (ei, &a) in pi.poly.iter().enumerate() {
                let c = pi.poly[(ei + 1) % pi.poly.len()];
                let edge_i = c - a;
                let len_i = edge_i.norm();
                if len_i < 1e-4 {
                    continue;
                }
                let ni = Point2::new(edge_i.z / len_i, -edge_i.x / len_i);
                let mid_i = a.lerp(c, 0.5);
                for (ej, &d) in pj.poly.iter().enumerate() {
                    let e = pj.poly[(ej + 1) % pj.poly.len()];
                    let edge_j = e - d;
                    let len_j = edge_j.norm();
                    if len_j < 1e-4 {
                        continue;
                    }
                    let nj = Point2::new(edge_j.z / len_j, -edge_j.x / len_j);
                    if ni.dot(nj) > -0.82 {
                        continue;
                    }
                    let (dist_mid, _, _) = closest_point_on_segment(mid_i, d, e);
                    let mid_j = d.lerp(e, 0.5);
                    let (dist_mid_j, _, _) = closest_point_on_segment(mid_j, a, c);
                    if dist_mid <= 0.55 || dist_mid_j <= 0.55 {
                        result[i][ei] = true;
                        result[j][ej] = true;
                    }
                }
            }
        }
    }
    result
}

fn street_facades_from_grid(
    b: &BuildingInput,
    prep: &PreparedBuilding,
    grid: &RoadSpatialGrid<'_>,
    max_distance_m: f64,
) -> Vec<StreetFacingFacade> {
    let mut out = Vec::new();
    let n = prep.poly.len();
    let h = b.effective_height_m() as f64;
    for i in 0..n {
        let a = prep.poly[i];
        let c = prep.poly[(i + 1) % n];
        let edge = c - a;
        let len = edge.norm();
        if len < 1.5 {
            continue;
        }
        let out_n = Point2::new(edge.z / len, -edge.x / len);
        let mid = a.lerp(c, 0.5);
        let mut best_dist = f64::INFINITY;
        for &seg_idx in grid.candidates_at(mid.x, mid.z) {
            let seg = &grid.segments[seg_idx as usize];
            let (d_center, _, proj) =
                closest_point_on_segment(mid, seg.a.xz(), seg.b.xz());
            let edge_dist = (d_center - seg.half_width).max(0.0);
            if edge_dist > max_distance_m {
                continue;
            }
            let to_road = proj - mid;
            let norm_r = to_road.norm();
            if norm_r > 1e-4 && out_n.dot(to_road) / norm_r < 0.25 {
                continue;
            }
            best_dist = best_dist.min(edge_dist);
        }
        if best_dist <= max_distance_m {
            out.push(StreetFacingFacade {
                building_id: b.id,
                start_xz: a,
                end_xz: c,
                outward_normal: out_n,
                width_m: len,
                ground_y: prep.ground_y,
                height_m: h,
                street_distance_m: best_dist,
            });
        }
    }
    out.sort_by(|x, y| {
        x.street_distance_m
            .partial_cmp(&y.street_distance_m)
            .unwrap_or(std::cmp::Ordering::Equal)
            .then_with(|| {
                y.width_m
                    .partial_cmp(&x.width_m)
                    .unwrap_or(std::cmp::Ordering::Equal)
            })
    });
    out
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum BuildingClass {
    Church,
    Public,
    Monument,
    IndustrialHall,
    TownBuilding,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum RoofShapeKind {
    Flat,
    Gabled,
    Hipped,
    Pyramidal,
}

/// Pitch, as a fraction of the half span, from which a region's roofs are gabled instead of hipped.
///
/// The shallow tiles of the south hip into a low pyramid; the steep roofs of the Atlantic north and
/// the slate mountains are gabled, which is what a street there shows.
const STEEP_PITCH_RISE: f64 = 0.28;

fn is_residential_like(kind_tag: &str) -> bool {
    matches!(
        kind_tag,
        "residential"
            | "1_residential"
            | "house"
            | "farmhouse"
            | "apartments"
            | "terrace"
            | "detached"
            | "semidetached_house"
            | "bungalow"
            | "villa"
            | "cabin"
            | "dormitory"
    )
}

fn is_industrial_tag(kind_tag: &str) -> bool {
    if kind_tag.contains("farmhouse") {
        return false;
    }
    kind_tag.contains("industrial")
        || kind_tag.contains("agricult")
        || kind_tag.contains("warehouse")
        || kind_tag.contains("farm_auxiliary")
        || kind_tag.contains("barn")
        || kind_tag.contains("shed")
        || kind_tag.contains("hangar")
        || kind_tag.contains("manufacture")
        || kind_tag.contains("garages")
        || kind_tag.contains("greenhouse")
        || kind_tag.contains("stable")
        || kind_tag.contains("cowshed")
        || kind_tag.contains("silo")
        || kind_tag.contains("ancillary")
}

fn is_public_tag(kind_tag: &str) -> bool {
    kind_tag.contains("public")
        || matches!(
            kind_tag,
            "civic"
                | "townhall"
                | "government"
                | "school"
                | "hospital"
                | "university"
                | "kindergarten"
                | "fire_station"
                | "police"
                | "library"
                | "museum"
                | "courthouse"
        )
}

fn classify_building(b: &BuildingInput, prep: &PreparedBuilding, kind_tag: &str) -> BuildingClass {
    let amenity = b
        .amenity_or_shop
        .as_deref()
        .unwrap_or("")
        .to_ascii_lowercase();
    if kind_tag.contains("church")
        || kind_tag.contains("chapel")
        || kind_tag.contains("cathedral")
        || kind_tag.contains("temple")
        || kind_tag.contains("mosque")
        || kind_tag.contains("synagogue")
        || kind_tag.contains("religious")
        || amenity == "place_of_worship"
    {
        return BuildingClass::Church;
    }
    if kind_tag.contains("castle")
        || kind_tag.contains("fort")
        || kind_tag.contains("tower")
        || kind_tag.contains("ruins")
        || matches!(amenity.as_str(), "castle" | "fort" | "tower" | "ruins")
        || (prep.perim <= 24.0
            && b.levels.is_none()
            && b.effective_height_m() >= 9.0
            && !is_residential_like(kind_tag)
            && !is_industrial_tag(kind_tag)
            && !is_public_tag(kind_tag))
    {
        return BuildingClass::Monument;
    }
    if is_public_tag(kind_tag) {
        return BuildingClass::Public;
    }
    let levels = b.levels.unwrap_or(1);
    if (is_industrial_tag(kind_tag) && levels <= 5)
        || (levels <= 1
            && b.effective_height_m() <= 6.5
            && prep.area >= 220.0
            && !is_residential_like(kind_tag)
            && !kind_tag.contains("commercial")
            && !kind_tag.contains("retail")
            && !kind_tag.contains("office"))
    {
        return BuildingClass::IndustrialHall;
    }
    BuildingClass::TownBuilding
}

fn parse_osm_colour(raw: &str) -> Option<[u8; 3]> {
    let s = raw.trim().to_ascii_lowercase();
    let hex = s.strip_prefix('#').unwrap_or(&s);
    if hex.len() == 6 && hex.bytes().all(|b| b.is_ascii_hexdigit()) {
        let r = u8::from_str_radix(&hex[0..2], 16).ok()?;
        let g = u8::from_str_radix(&hex[2..4], 16).ok()?;
        let b = u8::from_str_radix(&hex[4..6], 16).ok()?;
        return Some([r, g, b]);
    }
    if hex.len() == 3 && hex.bytes().all(|b| b.is_ascii_hexdigit()) {
        let expand = |i: usize| -> Option<u8> {
            let v = u8::from_str_radix(&hex[i..i + 1], 16).ok()?;
            Some(v * 17)
        };
        return Some([expand(0)?, expand(1)?, expand(2)?]);
    }
    Some(match s.as_str() {
        "white" => [242, 240, 234],
        "offwhite" | "off-white" | "ivory" | "cream" => [234, 226, 206],
        "beige" | "sand" | "tan" => [216, 198, 166],
        "ochre" | "yellow" => [218, 178, 102],
        "orange" => [214, 138, 76],
        "salmon" | "pink" => [224, 174, 154],
        "terracotta" | "brick" => [186, 98, 72],
        "red" => [178, 66, 56],
        "darkred" | "maroon" => [128, 48, 44],
        "brown" => [146, 106, 78],
        "darkbrown" => [96, 68, 48],
        "grey" | "gray" => [150, 152, 154],
        "lightgrey" | "lightgray" | "silver" => [194, 196, 198],
        "darkgrey" | "darkgray" | "slate" | "charcoal" => [96, 102, 108],
        "black" => [48, 50, 54],
        "green" => [118, 148, 118],
        "darkgreen" | "olive" => [88, 112, 82],
        "blue" | "lightblue" => [124, 152, 184],
        "darkblue" => [64, 86, 122],
        _ => return None,
    })
}

fn with_tint_suffix(base: &str, tint: Option<[u8; 3]>) -> String {
    match tint {
        Some([r, g, b]) => format!("{base}#{r:02x}{g:02x}{b:02x}"),
        None => base.to_string(),
    }
}

fn resolve_roof_shape(
    b: &BuildingInput,
    class: BuildingClass,
    levels: u32,
    aspect: f64,
    area: f64,
    style: &'static RoofStyle,
) -> RoofShapeKind {
    if let Some(raw) = b.roof_shape.as_deref() {
        match raw.trim().to_ascii_lowercase().as_str() {
            "flat" => return RoofShapeKind::Flat,
            "gabled" | "skillion" | "lean_to" | "saltbox" | "gambrel" => {
                return RoofShapeKind::Gabled
            }
            "hipped" | "half-hipped" | "mansard" => return RoofShapeKind::Hipped,
            "pyramidal" | "dome" | "onion" | "cone" | "tent" => return RoofShapeKind::Pyramidal,
            _ => {}
        }
    }
    match class {
        BuildingClass::Monument => RoofShapeKind::Flat,
        BuildingClass::IndustrialHall => RoofShapeKind::Gabled,
        BuildingClass::Church => {
            if aspect >= 1.35 {
                RoofShapeKind::Gabled
            } else {
                RoofShapeKind::Hipped
            }
        }
        BuildingClass::Public | BuildingClass::TownBuilding => {
            // A block of flats and a wide nave are roofed flat wherever they stand: the flat roof
            // is the only one that covers four floors or a wide footprint with a cheap top. What
            // the region does with a house decides the rest.
            if levels >= 4 || area >= 400.0 {
                return RoofShapeKind::Flat;
            }
            // What the region does with a house: the azotea of the islands and the levant, the
            // tiled pitch of the rest.
            if style.is_flat(b.id) {
                return RoofShapeKind::Flat;
            }
            if style.pitch_rise >= STEEP_PITCH_RISE {
                // The steep roofs of the north are gabled: the gable wall is what a street there
                // shows, and hipping a steep roof wastes the triangle.
                RoofShapeKind::Gabled
            } else {
                RoofShapeKind::Hipped
            }
        }
    }
}

/// One quad of the painted facade atlas laid on the wall `(a, c)`.
///
/// `t0`/`t1` run along the wall from `a` to `c` as fractions of its length, `y0`/`y1` are absolute
/// elevations. Looking at a wall from outside, the outward normal points to the right of `a -> c`,
/// so the first corner of the wall is on the right of the picture and takes the right edge of the
/// cell: a painted door keeps its handle on the side it was drawn.
#[allow(clippy::too_many_arguments)]
fn push_cell_quad(
    mesh: &mut MeshData,
    a: Point2,
    c: Point2,
    out_n: Point2,
    t0: f64,
    t1: f64,
    y0: f64,
    y1: f64,
    cell: u32,
    offset_m: f64,
) {
    let [u0, v0, u1, v1] = facade::cell_uv(cell);
    let p0 = a.lerp(c, t0) + out_n.scale(offset_m);
    let p1 = a.lerp(c, t1) + out_n.scale(offset_m);
    let n3 = [out_n.x as f32, 0.0, out_n.z as f32];
    mesh.push_quad(
        Vertex { pos: [p0.x as f32, y0 as f32, p0.z as f32], normal: n3, uv: [u1, v0] },
        Vertex { pos: [p1.x as f32, y0 as f32, p1.z as f32], normal: n3, uv: [u0, v0] },
        Vertex { pos: [p1.x as f32, y1 as f32, p1.z as f32], normal: n3, uv: [u0, v1] },
        Vertex { pos: [p0.x as f32, y1 as f32, p0.z as f32], normal: n3, uv: [u1, v1] },
    );
}

/// The face of `poly` whose wall is the given street facade, if any.
///
/// The facade list is sorted by distance, so the mesher cannot use its order: it looks the wall up
/// by its two corners.
fn street_face_index(street_faces: &[StreetFacingFacade], a: Point2, c: Point2) -> Option<usize> {
    street_faces.iter().position(|face| {
        (face.start_xz.dist(a) < 1e-6 && face.end_xz.dist(c) < 1e-6)
            || (face.start_xz.dist(c) < 1e-6 && face.end_xz.dist(a) < 1e-6)
    })
}

/// Everything a house lays on one of its walls: the openings of the plan, the quoins of its two
/// corners, the plinth at its foot and the shadow under the eave.
/// How far a balcony stands out of its wall (m).
const BALCONY_DEPTH_M: f64 = 0.55;

#[allow(clippy::too_many_arguments)]
fn emit_face_facade(
    building_id: u64,
    face_index: usize,
    a: Point2,
    c: Point2,
    out_n: Point2,
    len: f64,
    ground_y: f64,
    wall_height: f64,
    levels: u32,
    street_face: bool,
    takes_door: bool,
    shop: bool,
    plinth: bool,
    features: &mut MeshData,
    ironwork: &mut MeshData,
    eave_shade: &mut MeshData,
    stone: &mut MeshData,
    level_at: &dyn Fn(Point2) -> f64,
) -> Vec<facade::Opening> {
    if len < 1e-4 || wall_height < 1.5 {
        return Vec::new();
    }
    let wall_top = ground_y + wall_height;
    let request = FaceRequest {
        building_id,
        face_index,
        wall_len_m: len,
        wall_height_m: wall_height,
        levels,
        street_face,
        takes_door,
        shop,
    };
    // The ground under the lip of a balcony, above the foot of the wall.
    let planned = facade::plan_face_on_ground(&request, |along| {
        let p = a.lerp(c, along / len) + out_n.scale(BALCONY_DEPTH_M);
        level_at(p) - ground_y
    });

    // The openings of the plan, each one a quad of its atlas cell 2 cm off the wall so the reveal
    // and the sill stand in front of the render instead of fighting it.
    for opening in &planned {
        let t_half = (opening.width_m * 0.5) / len;
        let t_centre = opening.centre_m / len;
        let (t0, t1) = (t_centre - t_half, t_centre + t_half);
        let y0 = ground_y + opening.sill_m;
        let y1 = y0 + opening.height_m;
        push_cell_quad(features, a, c, out_n, t0, t1, y0, y1, opening.kind.cell(), 0.02);

        // Folded-back shutters, one leaf on each side of the opening, standing on the wall.
        if opening.shutters {
            let leaf_m = 0.42;
            let leaf_t = leaf_m / len;
            let gap_t = 0.04 / len;
            let shutter_h = opening.height_m.min(1.30);
            if t0 - gap_t - leaf_t > CORNER_MARGIN_M / len - 0.4 {
                push_cell_quad(
                    features,
                    a,
                    c,
                    out_n,
                    t0 - gap_t - leaf_t,
                    t0 - gap_t,
                    y0,
                    y0 + shutter_h,
                    CELL_SHUTTER,
                    0.015,
                );
            }
            if t1 + gap_t + leaf_t < 1.0 - CORNER_MARGIN_M / len + 0.4 {
                push_cell_quad(
                    features,
                    a,
                    c,
                    out_n,
                    t1 + gap_t,
                    t1 + gap_t + leaf_t,
                    y0,
                    y0 + shutter_h,
                    CELL_SHUTTER,
                    0.015,
                );
            }
        }

        // A balcony: a stone slab under the door and its forged railing at the outer edge.
        if opening.balcony {
            let slab_t0 = (t0 - 0.28 / len).max(0.02);
            let slab_t1 = (t1 + 0.28 / len).min(0.98);
            let p0 = a.lerp(c, slab_t0);
            let p1 = a.lerp(c, slab_t1);
            let depth = BALCONY_DEPTH_M;
            let lip0 = p0 + out_n.scale(depth);
            let lip1 = p1 + out_n.scale(depth);
            let n_up = [0.0, 1.0, 0.0];
            let u_pad = 0.6;
            stone.push_quad(
                Vertex { pos: [p0.x as f32, y0 as f32, p0.z as f32], normal: n_up, uv: [0.0, 0.0] },
                Vertex { pos: [p1.x as f32, y0 as f32, p1.z as f32], normal: n_up, uv: [u_pad, 0.0] },
                Vertex { pos: [lip1.x as f32, y0 as f32, lip1.z as f32], normal: n_up, uv: [u_pad, 0.3] },
                Vertex { pos: [lip0.x as f32, y0 as f32, lip0.z as f32], normal: n_up, uv: [0.0, 0.3] },
            );
            // The railing is a cut-out card of the atlas standing on the lip of the slab.
            let rail_t0 = slab_t0 + 0.02;
            let rail_t1 = slab_t1 - 0.02;
            let ra = a.lerp(c, rail_t0) + out_n.scale(depth - 0.04);
            let rc = a.lerp(c, rail_t1) + out_n.scale(depth - 0.04);
            let n3 = [out_n.x as f32, 0.0, out_n.z as f32];
            let [iu0, iv0, iu1, iv1] = facade::cell_uv(CELL_IRON);
            // A railing card covers 2.2 m of balcony; a narrower one keeps the same opening and
            // reads as the same forged bar spacing.
            let span = (ra.dist(rc) / 2.20).clamp(0.15, 1.0) as f32;
            let u_rail = iu0 + (iu1 - iu0) * span;
            ironwork.push_quad(
                Vertex { pos: [ra.x as f32, y0 as f32, ra.z as f32], normal: n3, uv: [u_rail, iv0] },
                Vertex { pos: [rc.x as f32, y0 as f32, rc.z as f32], normal: n3, uv: [iu0, iv0] },
                Vertex { pos: [rc.x as f32, (y0 + 1.05) as f32, rc.z as f32], normal: n3, uv: [iu0, iv1] },
                Vertex { pos: [ra.x as f32, (y0 + 1.05) as f32, ra.z as f32], normal: n3, uv: [u_rail, iv1] },
            );
        }
    }

    // Quoins: the dressed stones of the corner, one column at each end of the wall. A wall taller
    // than one storey takes one column per storey so the stones keep their size.
    let columns = ((wall_height / QUOIN_HEIGHT_M).ceil() as usize).max(1);
    let column_h = wall_height / columns as f64;
    let quoin_t = QUOIN_WIDTH_M / len;
    for column in 0..columns {
        let y0 = ground_y + column as f64 * column_h;
        let y1 = y0 + column_h;
        push_cell_quad(features, a, c, out_n, 0.0, quoin_t, y0, y1, CELL_QUOIN, 0.012);
        push_cell_quad(
            features,
            a,
            c,
            out_n,
            1.0 - quoin_t,
            1.0,
            y0,
            y1,
            CELL_QUOIN,
            0.012,
        );
    }

    // The plinth (zócalo): the stone the house stands on, cut where a door or a garage reaches the
    // ground.
    if plinth {
        let mut cuts: Vec<(f64, f64)> = planned
            .iter()
            .filter(|opening| opening.kind.reaches_ground() && opening.sill_m < PLINTH_HEIGHT_M)
            .map(|opening| {
                (
                    (opening.clearance_m() - 0.06) / len,
                    (opening.centre_m + opening.width_m * 0.5 + 0.06) / len,
                )
            })
            .collect();
        cuts.sort_by(|x, y| x.0.partial_cmp(&y.0).unwrap_or(std::cmp::Ordering::Equal));
        let mut start = 0.0_f64;
        let mut spans = Vec::new();
        for (cut0, cut1) in cuts {
            if cut0 > start {
                spans.push((start, cut0));
            }
            start = start.max(cut1);
        }
        if start < 1.0 {
            spans.push((start, 1.0));
        }
        for (s0, s1) in spans {
            if s1 - s0 < 1e-3 {
                continue;
            }
            let p0 = a.lerp(c, s0) + out_n.scale(0.012);
            let p1 = a.lerp(c, s1) + out_n.scale(0.012);
            let n3 = [out_n.x as f32, 0.0, out_n.z as f32];
            let u_len = (len * (s1 - s0) / 2.4) as f32;
            let v_len = (PLINTH_HEIGHT_M / 2.4) as f32;
            stone.push_quad(
                Vertex { pos: [p0.x as f32, (ground_y - 0.06) as f32, p0.z as f32], normal: n3, uv: [u_len, 0.0] },
                Vertex { pos: [p1.x as f32, (ground_y - 0.06) as f32, p1.z as f32], normal: n3, uv: [0.0, 0.0] },
                Vertex { pos: [p1.x as f32, (ground_y + PLINTH_HEIGHT_M) as f32, p1.z as f32], normal: n3, uv: [0.0, v_len] },
                Vertex { pos: [p0.x as f32, (ground_y + PLINTH_HEIGHT_M) as f32, p0.z as f32], normal: n3, uv: [u_len, v_len] },
            );
        }
    }

    // The shadow of the eave on the top of a street wall: the band that makes a facade look deep
    // from the driver's seat.
    if street_face && wall_top - EAVE_BAND_M > ground_y + 1.0 {
        let p0 = a + out_n.scale(0.035);
        let p1 = c + out_n.scale(0.035);
        let n3 = [out_n.x as f32, 0.0, out_n.z as f32];
        let [su0, sv0, su1, sv1] = facade::cell_uv(CELL_EAVE_SHADE);
        // The band covers 2 m of wall per card; a longer wall keeps the same fade and repeats only
        // the shadow, which is uniform along its length.
        let span = (len / 2.0).clamp(0.25, 1.0) as f32;
        let u_shade = su0 + (su1 - su0) * span;
        eave_shade.push_quad(
            Vertex { pos: [p0.x as f32, (wall_top - EAVE_BAND_M) as f32, p0.z as f32], normal: n3, uv: [u_shade, sv0] },
            Vertex { pos: [p1.x as f32, (wall_top - EAVE_BAND_M) as f32, p1.z as f32], normal: n3, uv: [su0, sv0] },
            Vertex { pos: [p1.x as f32, wall_top as f32, p1.z as f32], normal: n3, uv: [su0, sv1] },
            Vertex { pos: [p0.x as f32, wall_top as f32, p0.z as f32], normal: n3, uv: [u_shade, sv1] },
        );
    }
    planned
}

fn footprint_obb(poly: &[Point2]) -> (Point2, Point2, f64, f64, f64, f64) {
    let n = poly.len();
    let mut best_u = Point2::new(1.0, 0.0);
    let mut best_len = 0.0;
    for i in 0..n {
        let e = poly[(i + 1) % n] - poly[i];
        let l = e.norm();
        if l > best_len {
            best_len = l;
            best_u = Point2::new(e.x / l, e.z / l);
        }
    }
    let best_v = Point2::new(-best_u.z, best_u.x);
    let mut u_min = f64::INFINITY;
    let mut u_max = f64::NEG_INFINITY;
    let mut v_min = f64::INFINITY;
    let mut v_max = f64::NEG_INFINITY;
    for p in poly {
        let u = p.dot(best_u);
        let v = p.dot(best_v);
        u_min = u_min.min(u);
        u_max = u_max.max(u);
        v_min = v_min.min(v);
        v_max = v_max.max(v);
    }
    if u_max - u_min < v_max - v_min {
        (best_v, Point2::new(-best_v.z, best_v.x), v_min, v_max, u_min, u_max)
    } else {
        (best_u, best_v, u_min, u_max, v_min, v_max)
    }
}

impl MeshGenerator {
    fn emit_building(
        &self,
        b: &BuildingInput,
        prep: &PreparedBuilding,
        is_party_wall: &[bool],
        (cover, index): (&crate::building_cover::Cover<'_>, usize),
        road_grid: &RoadSpatialGrid<'_>,
        terrain: &dyn TerrainSampler,
        chunk_map: &mut BTreeMap<(i32, i32), Vec<MeshData>>,
    ) {
        let poly = &prep.poly;
        let n = poly.len();
        if n < 3 {
            return;
        }
        let kind_tag = b
            .kind
            .as_deref()
            .unwrap_or("generic")
            .to_lowercase()
            .replace(' ', "_");
        let class = classify_building(b, prep, &kind_tag);
        // A house raised over the hill behind it has more floors to the street, not taller ones.
        let raise_m = prep.roof_y - prep.ground_y - f64::from(b.effective_height_m());
        let raised = (raise_m / 3.2).round().max(0.0) as u32;
        let levels = b
            .levels
            .filter(|&l| l > 0)
            .unwrap_or_else(|| (b.effective_height_m() / 3.2).round().max(1.0) as u32)
            + raised;
        let stories = b
            .levels
            .filter(|&l| l > 0)
            .map(|l| l as f32)
            .unwrap_or_else(|| (b.effective_height_m() / 3.2).round().max(1.0))
            + raised as f32;
        let (u_axis, v_axis, u_min, u_max, v_min, v_max) = footprint_obb(poly);
        let major_span = (u_max - u_min).max(2.0);
        let minor_span = (v_max - v_min).max(2.0);
        let aspect = major_span / minor_span;

        let street_faces = street_facades_from_grid(b, prep, road_grid, 35.0);

        // A petrol station is not a village house.
        if crate::fuel_station::is_fuel_station(b.amenity_or_shop.as_deref()) {
            let tris = ear_clip_triangulate_xz(poly);
            let meshes = if crate::fuel_station::is_canopy(b) {
                let blocked = |p: Point2| {
                    road_grid.candidates_at(p.x, p.z).iter().any(|&i| {
                        let seg = &road_grid.segments[i as usize];
                        closest_point_on_segment(p, seg.a.xz(), seg.b.xz()).0 < seg.half_width + 0.6
                    })
                };
                // The totem stands by the nearest street, just short of its edge.
                let totem = street_faces
                    .iter()
                    .filter(|f| f.street_distance_m >= 2.0)
                    .map(|f| f.start_xz + f.outward_normal.scale(f.street_distance_m - 1.2))
                    .find(|&p| !blocked(p));
                crate::fuel_station::canopy_meshes(b.id, poly, &tris, prep.ground_y, &blocked, totem)
            } else {
                crate::fuel_station::shop_meshes(b.id, poly, &tris, prep.ground_y)
            };
            for mesh in meshes {
                self.insert_mesh(prep.centroid, mesh, chunk_map);
            }
            return;
        }

        // A tall, broad block in front of a wide street or a residential one is the brick front
        // of a town avenue. A four-storey old-town house is smaller: it keeps the stone and
        // render of the old town.
        let (widest_street, urban_street) = widest_road_near(road_grid, prep.centroid, 30.0);
        let avenue_block = class == BuildingClass::TownBuilding
            && levels >= 4
            && prep.area >= 150.0
            && (urban_street || widest_street >= 7.0);

        let building_tint = b
            .building_colour
            .as_deref()
            .and_then(parse_osm_colour)
            .or(avenue_block.then_some(BRICK_TINT));
        let roof_tint = b.roof_colour.as_deref().and_then(parse_osm_colour);
        let bmat_tag = b
            .building_material
            .as_deref()
            .unwrap_or("")
            .to_ascii_lowercase();
        // The wall a village house wears, hashed from its id: every face of the house uses it and
        // the openings of the plan are laid on it. Which finishes are in the palette is the place's
        // business (whitewash in the south and the islands, stone in the north), not a coin.
        let house_finish = self.region.wall_finish(b.id);

        let (wall_material, base_wall_name, blind_material, blind_name) = match class {
            BuildingClass::Monument => (
                MeshMaterial::Stone,
                "wall".to_string(),
                MeshMaterial::Stone,
                "wall".to_string(),
            ),
            BuildingClass::Church | BuildingClass::Public => (
                MeshMaterial::Stone,
                "stone".to_string(),
                MeshMaterial::Stone,
                "stone".to_string(),
            ),
            BuildingClass::IndustrialHall => {
                // Agricultural halls alternate between corrugated cladding and concrete-block walls.
                let use_block = kind_tag.contains("agricult") && b.id % 2 == 1;
                if use_block {
                    let name = with_tint_suffix("concrete", building_tint);
                    (
                        MeshMaterial::Concrete,
                        name.clone(),
                        MeshMaterial::Concrete,
                        name,
                    )
                } else {
                    let ind_tint = building_tint.or(match b.id % 3 {
                        1 => Some([216, 206, 182]),
                        2 => Some([158, 178, 162]),
                        _ => None,
                    });
                    let name = with_tint_suffix("industrial_wall", ind_tint);
                    (
                        MeshMaterial::IndustrialWall,
                        name.clone(),
                        MeshMaterial::IndustrialWall,
                        name,
                    )
                }
            }
            BuildingClass::TownBuilding => {
                // What the house is built of. A mapped material wins, then a mapped colour, and
                // without either tag the village palette decides from the id: ochre, white, cream
                // and grey renders, dressed stone, rubble and brick, all of them in a single
                // street instead of one render repeated on every box.
                let finish = house_finish;
                let (material, tint) = match bmat_tag.as_str() {
                    "brick" => (MeshMaterial::Brick, None),
                    "metal" | "steel" | "corrugated_metal" => (MeshMaterial::IndustrialWall, None),
                    "concrete" => (MeshMaterial::Concrete, None),
                    "stone" | "limestone" | "sandstone" | "granite" | "masonry" | "rubble" => {
                        if finish == WallFinish::Rubble {
                            (MeshMaterial::StoneRubble, None)
                        } else {
                            (MeshMaterial::Stone, None)
                        }
                    }
                    // A colour the mapper saw on the wall is the render the owner painted, over
                    // anything the palette would have chosen.
                    _ => match building_tint {
                        Some(tint) => (MeshMaterial::Plaster, Some(tint)),
                        None => (finish.material(), finish.tint()),
                    },
                };
                let name = with_tint_suffix(building_wall_name(material), tint);
                // A medianera is the same wall as the street facade, only blind: the render of a
                // house does not change from one face to the next.
                (material, name.clone(), material, name)
            }
        };

        let wall_base_y = if prep.ground_y - prep.min_h > 0.25 {
            prep.ground_y
        } else {
            prep.base_y
        };
        // The repeat of a village wall: the dressed stone, the rubble and the brick are laid at the
        // size a mason sets them, 2.4 m to the tile, and the renders keep their own quieter scale.
        let bay_tile = match wall_material {
            MeshMaterial::Stone | MeshMaterial::StoneRubble | MeshMaterial::Brick => 2.4,
            other => other.uv_tile_m() as f64,
        };
        let floor_h = (prep.roof_y - prep.ground_y) / (stories as f64).max(1.0);
        let v_at_wall_base = if (wall_base_y - prep.ground_y).abs() < 1e-4 {
            0.0
        } else {
            ((wall_base_y - prep.ground_y) / floor_h.max(0.5)) as f32
        };
        // A town wall is painted at world scale now that no window grid is stretched over it: the
        // courses have to keep their height whatever the floor count of the house is.
        let v_at_roof = ((prep.roof_y - wall_base_y) / bay_tile.max(0.1)) as f32;

        let mut walls = MeshData::new(
            format!("bldg_{}", b.id),
            base_wall_name.clone(),
            SurfaceKind::Wall,
            wall_material,
            false,
        );
        let mut blind_walls = MeshData::new(
            format!("bldg_{}_blind", b.id),
            blind_name,
            SurfaceKind::Wall,
            blind_material,
            false,
        );

        // The part of a wall that starts over the roof of a neighbour is a mesh of its own: the
        // foot of `bldg_<id>` is later let down to the ground, and this one has no foot.
        let mut upper_walls = MeshData::new(
            format!("bldg_{}_upper", b.id),
            base_wall_name.clone(),
            SurfaceKind::Wall,
            wall_material,
            false,
        );
        let spans: Vec<Vec<crate::building_cover::Span>> =
            (0..n).map(|edge| cover.spans(index, edge)).collect();

        let mut longest_wall: Option<(Point2, Point2, Point2, f64)> = None;
        for i in 0..n {
            let a = poly[i];
            let c = poly[(i + 1) % n];
            let edge = c.sub(a);
            let len = edge.norm();
            if len < 1e-4 {
                continue;
            }
            let out_n = Point2::new(edge.z / len, -edge.x / len);
            if longest_wall.is_none_or(|(_, _, _, best_l)| len > best_l) {
                longest_wall = Some((a, c, out_n, len));
            }
            let n3 = [out_n.x as f32, 0.0, out_n.z as f32];
            let is_blind = class == BuildingClass::TownBuilding
                && (len < 1.5 || is_party_wall.get(i).copied().unwrap_or(false));
            let (u_end, v_low, v_top) = if is_blind {
                let u_len = (len / bay_tile.max(0.1)).round().max(1.0) as f32;
                (u_len, 0.0, v_at_roof.max(0.2))
            } else {
                // Both axes advance in world metres: a village wall no longer has to snap its
                // repeat to a whole number of window bays, because no window is painted in it.
                let v_top = match class {
                    BuildingClass::TownBuilding => v_at_roof.max(0.2),
                    _ => stories,
                };
                ((len / bay_tile) as f32, v_at_wall_base, v_top)
            };
            for span in &spans[i] {
                let y0 = wall_base_y.max(span.hidden_to);
                if prep.roof_y - y0 < 0.05 {
                    continue;
                }
                let (p, q) = (a.lerp(c, span.t0), a.lerp(c, span.t1));
                let (u0, u1) = (u_end * span.t0 as f32, u_end * span.t1 as f32);
                let up = ((y0 - wall_base_y) / (prep.roof_y - wall_base_y).max(0.1)) as f32;
                let v0 = v_low + (v_top - v_low) * up;
                let mesh = if y0 > wall_base_y + 1e-3 {
                    &mut upper_walls
                } else if is_blind {
                    &mut blind_walls
                } else {
                    &mut walls
                };
                mesh.push_quad(
                    Vertex { pos: [p.x as f32, y0 as f32, p.z as f32], normal: n3, uv: [u0, v0] },
                    Vertex { pos: [q.x as f32, y0 as f32, q.z as f32], normal: n3, uv: [u1, v0] },
                    Vertex { pos: [q.x as f32, prep.roof_y as f32, q.z as f32], normal: n3, uv: [u1, v_top] },
                    Vertex { pos: [p.x as f32, prep.roof_y as f32, p.z as f32], normal: n3, uv: [u0, v_top] },
                );
            }
        }

        // Town houses: the openings of every street wall, the quoins of every corner, the plinth
        // and the shadow of the eave. This is what turns the boxes of a village into houses with
        // doors, windows and storeys a driver can count.
        if class == BuildingClass::TownBuilding {
            let mut features = MeshData::new(
                format!("bldg_{}_facade", b.id),
                "facade_atlas".to_string(),
                SurfaceKind::Wall,
                MeshMaterial::FacadeAtlas,
                false,
            );
            let mut ironwork = MeshData::new(
                format!("bldg_{}_iron", b.id),
                "facade_iron".to_string(),
                SurfaceKind::Wall,
                MeshMaterial::FacadeIron,
                false,
            );
            let mut eave_shade = MeshData::new(
                format!("bldg_{}_eave", b.id),
                "eave_shade".to_string(),
                SurfaceKind::Wall,
                MeshMaterial::EaveShade,
                false,
            );
            let plinth_finish = match house_finish {
                WallFinish::Ashlar => MeshMaterial::Stone,
                _ => MeshMaterial::StoneRubble,
            };
            let mut stone = MeshData::new(
                format!("bldg_{}_zocalo", b.id),
                building_wall_name(plinth_finish).to_string(),
                SurfaceKind::Wall,
                plinth_finish,
                false,
            );
            let mut board = MeshData::new(
                format!("bldg_{}_sign", b.id),
                with_tint_suffix(building_wall_name(MeshMaterial::Plaster), Some([232, 226, 207])),
                SurfaceKind::Wall,
                MeshMaterial::Plaster,
                false,
            );
            let mut letters = MeshData::new(
                format!("bldg_{}_letters", b.id),
                with_tint_suffix(building_wall_name(MeshMaterial::Plaster), Some([46, 38, 34])),
                SurfaceKind::Wall,
                MeshMaterial::Plaster,
                false,
            );
            let shop = self.shops.get(&b.id);
            let mut board_hung = false;
            let mut awning = MeshData::new(
                format!("bldg_{}_toldo", b.id),
                "tent_canvas".to_string(),
                SurfaceKind::Wall,
                MeshMaterial::TentCanvas,
                false,
            );
            // The door goes on the widest street wall of the house, the way a village row opens
            // to its street.
            let door_edge = (0..n)
                .filter(|i| {
                    let a = poly[*i];
                    let c = poly[(*i + 1) % n];
                    !is_party_wall.get(*i).copied().unwrap_or(false)
                        && street_face_index(&street_faces, a, c).is_some()
                })
                .max_by(|x, y| {
                    let len = |i: usize| poly[i].dist(poly[(i + 1) % n]);
                    len(*x).partial_cmp(&len(*y)).unwrap_or(std::cmp::Ordering::Equal)
                });
            let wall_height = prep.roof_y - prep.ground_y;
            for i in 0..n {
                if is_party_wall.get(i).copied().unwrap_or(false) {
                    continue;
                }
                let a = poly[i];
                let c = poly[(i + 1) % n];
                let edge = c.sub(a);
                let len = edge.norm();
                if len < 1e-4 {
                    continue;
                }
                let out_n = Point2::new(edge.z / len, -edge.x / len);
                let face = street_face_index(&street_faces, a, c);
                let street_distance_m = face.map_or(f64::INFINITY, |f| street_faces[f].street_distance_m);
                // Only the stretches no neighbour covers carry openings.
                let mut open: Vec<(f64, f64)> = Vec::new();
                for span in spans[i].iter().filter(|s| s.hidden_to <= prep.ground_y + 0.5) {
                    match open.last_mut() {
                        Some(last) if span.t0 - last.1 < 1e-6 => last.1 = span.t1,
                        _ => open.push((span.t0, span.t1)),
                    }
                }
                let widest = open
                    .iter()
                    .copied()
                    .max_by(|x, y| (x.1 - x.0).total_cmp(&(y.1 - y.0)));
                for &(t0, t1) in &open {
                    let (p, q) = (a.lerp(c, t0), a.lerp(c, t1));
                    let part = p.dist(q);
                    if part < 1.2 {
                        continue;
                    }
                    let takes_door = door_edge == Some(i) && widest == Some((t0, t1));
                    let planned = emit_face_facade(
                        b.id,
                        i,
                        p,
                        q,
                        out_n,
                        part,
                        prep.ground_y,
                        wall_height,
                        levels,
                        face.is_some(),
                        takes_door,
                        shop.is_some(),
                        house_finish.has_plinth(b.id),
                        &mut features,
                        &mut ironwork,
                        &mut eave_shade,
                        &mut stone,
                        &|at: Point2| street_level(at, road_grid, terrain),
                    );
                    let Some(shop) = shop else { continue };
                    for opening in planned.iter().filter(|o| o.kind == OpeningKind::Shop) {
                        let lip = p.lerp(q, opening.centre_m / part) + out_n.scale(0.9);
                        let window = crate::shopfront::ShopWindow {
                            a: p,
                            c: q,
                            out_n,
                            centre_m: opening.centre_m,
                            width_m: opening.width_m,
                            head_y: prep.ground_y + opening.sill_m + opening.height_m,
                            wall_top: prep.roof_y,
                            ground_outside_y: street_level(lip, road_grid, terrain),
                            street_distance_m,
                        };
                        let hung = crate::shopfront::push_awning(&window, &mut awning);
                        if !board_hung {
                            board_hung = crate::shopfront::push_board(
                                &window, shop, hung, &mut board, &mut letters,
                            );
                        }
                    }
                }
            }
            for mesh in [features, ironwork, eave_shade, stone, awning, board, letters] {
                if !mesh.is_empty() {
                    self.insert_mesh(prep.centroid, mesh, chunk_map);
                }
            }
        }

        // On sloped terrain, fill the downhill foundation skirt in stone so windows stay unstretched.
        if prep.ground_y - prep.base_y > 0.85 {
            let mut plinth = MeshData::new(
                format!("bldg_{}_plinth", b.id),
                "stone".to_string(),
                SurfaceKind::Wall,
                MeshMaterial::Stone,
                false,
            );
            let h_skirt = (prep.ground_y - prep.base_y) as f32;
            for i in 0..n {
                let a = poly[i];
                let c = poly[(i + 1) % n];
                let edge = c - a;
                let len = edge.norm();
                if len < 1e-4 {
                    continue;
                }
                let out_n = Point2::new(edge.z / len, -edge.x / len);
                let n3 = [out_n.x as f32, 0.0, out_n.z as f32];
                let u_len = (len / 4.0) as f32;
                let v_len = (h_skirt / 4.0).max(0.1);
                for span in spans[i].iter().filter(|s| s.hidden_to < prep.ground_y - 0.05) {
                    let (p, q) = (a.lerp(c, span.t0), a.lerp(c, span.t1));
                    let (u0, u1) = (u_len * span.t0 as f32, u_len * span.t1 as f32);
                    plinth.push_quad(
                        Vertex { pos: [p.x as f32, prep.base_y as f32, p.z as f32], normal: n3, uv: [u0, 0.0] },
                        Vertex { pos: [q.x as f32, prep.base_y as f32, q.z as f32], normal: n3, uv: [u1, 0.0] },
                        Vertex { pos: [q.x as f32, prep.ground_y as f32, q.z as f32], normal: n3, uv: [u1, v_len] },
                        Vertex { pos: [p.x as f32, prep.ground_y as f32, p.z as f32], normal: n3, uv: [u0, v_len] },
                    );
                }
            }
            self.insert_mesh(prep.centroid, plinth, chunk_map);
        }

        // Old-town houses stand on the kerb: pave the sliver between the wall and the
        // carriageway so no grass line shows under the facade. Where the mesher already drew a
        // raised sidewalk it covers this strip; where it did not, the paving reaches the wall.
        if !matches!(class, BuildingClass::IndustrialHall) {
            let mut apron = MeshData::new(
                format!("1PAVEMENT_bldg_{}_apron", b.id),
                "pavement",
                SurfaceKind::Pavement,
                MeshMaterial::Pavement,
                false,
            );
            for face in &street_faces {
                if !(0.15..=4.0).contains(&face.street_distance_m) || face.width_m < 1.5 {
                    continue;
                }
                let n = face.outward_normal;
                let w = face.street_distance_m;
                let a = face.start_xz;
                let c = face.end_xz;
                let pa = Point2::new(a.x + n.x * w, a.z + n.z * w);
                let pc = Point2::new(c.x + n.x * w, c.z + n.z * w);
                let ya = terrain.sample_height(a.x, a.z) + 0.02;
                let yc = terrain.sample_height(c.x, c.z) + 0.02;
                let ypa = terrain.sample_height(pa.x, pa.z) + 0.02;
                let ypc = terrain.sample_height(pc.x, pc.z) + 0.02;
                let u_len = (face.width_m / 2.0) as f32;
                let u_out = (w / 2.0) as f32;
                apron.push_quad(
                    Vertex { pos: [a.x as f32, ya as f32, a.z as f32], normal: [0.0, 1.0, 0.0], uv: [0.0, 0.0] },
                    Vertex { pos: [c.x as f32, yc as f32, c.z as f32], normal: [0.0, 1.0, 0.0], uv: [u_len, 0.0] },
                    Vertex { pos: [pc.x as f32, ypc as f32, pc.z as f32], normal: [0.0, 1.0, 0.0], uv: [u_len, u_out] },
                    Vertex { pos: [pa.x as f32, ypa as f32, pa.z as f32], normal: [0.0, 1.0, 0.0], uv: [0.0, u_out] },
                );
            }
            if !apron.is_empty() {
                self.insert_mesh(prep.centroid, apron, chunk_map);
            }
        }

        let roof_shape = if avenue_block && b.roof_shape.is_none() {
            RoofShapeKind::Flat
        } else {
            resolve_roof_shape(b, class, levels, aspect, prep.area, self.region)
        };
        // The top of a flat roof is not a roof of tiles: it is the lime screed, the gravel or the
        // concrete slab the owners walk on, and a slate roof is grey stone instead of clay.
        let flat_top = matches!(roof_shape, RoofShapeKind::Flat);
        let (roof_mat_enum, roof_mat_name) = match class {
            BuildingClass::IndustrialHall => (
                MeshMaterial::IndustrialRoof,
                with_tint_suffix("industrial_roof", roof_tint),
            ),
            _ => match (flat_top, self.region.covering) {
                (true, _) => (
                    MeshMaterial::Concrete,
                    with_tint_suffix("roof_deck", roof_tint.or(Some(self.region.deck_tint))),
                ),
                (false, RoofCovering::Slate) => (
                    MeshMaterial::Stone,
                    with_tint_suffix(
                        "roof_slate",
                        roof_tint.or(self.region.covering_tint),
                    ),
                ),
                (false, RoofCovering::Tile) => (MeshMaterial::Roof, with_tint_suffix("roof", roof_tint)),
            },
        };

        let mut roof = MeshData::new(
            format!("roof_bldg_{}", b.id),
            roof_mat_name,
            SurfaceKind::Wall,
            roof_mat_enum,
            false,
        );

        if class == BuildingClass::Monument {
            emit_monument_parapet(poly, prep.roof_y, &mut upper_walls);
        } else {
            let overhang = if class == BuildingClass::IndustrialHall {
                0.18
            } else {
                // A village eave hangs 0.38 m over the street: enough to read as an eave from the
                // driver's seat and to shade the wall under it, and the overhang every roof needs
                // for its soffit to be drawn instead of leaving a hole.
                0.38
            };
            let ridge_lift = if class == BuildingClass::IndustrialHall {
                // 10-15° low-slope industrial gable (~11.5°, tan ≈ 0.203)
                (minor_span * 0.5 * 0.203).clamp(0.85, 2.8)
            } else {
                // The pitch of the place: shallow under the sun of the south and the islands,
                // steep where it rains and the roof has to shed it.
                self.region.ridge_lift(minor_span)
            };
            // A house with a courtyard or a wing is roofed part by part, each with its own ridge.
            // The low industrial gable already follows its outline.
            let parts = match roof_shape {
                RoofShapeKind::Flat => None,
                RoofShapeKind::Gabled if class == BuildingClass::IndustrialHall => None,
                _ => crate::roof_plan::roof_parts(poly, &offset_eaves_outward(poly, overhang)),
            };
            match roof_shape {
                _ if parts.is_some() => {
                    for part in parts.iter().flatten() {
                        emit_roof_part(part, prep.roof_y, ridge_lift, minor_span, &mut roof);
                    }
                }
                RoofShapeKind::Flat => {
                    // Every flat roof ends in a parapet: it is what holds the water off the wall
                    // and what the skyline of an azotea reads as.
                    let parapet = self.region.parapet_for(b.id);
                    // What stands on the eaves goes with the upper walls: alone in `bldg_<id>`, a
                    // parapet would be let down to the ground as if it were the wall.
                    emit_flat_roof(poly, prep.roof_y, parapet, &spans, &mut upper_walls, &mut roof);
                    if class != BuildingClass::IndustrialHall
                        && self.region.has_roof_details(b.id)
                    {
                        emit_roof_details(
                            poly,
                            prep.centroid,
                            prep.roof_y,
                            b.id,
                            parapet,
                            &mut upper_walls,
                            &mut roof,
                        );
                    }
                }
                RoofShapeKind::Gabled => {
                    emit_gabled_roof(
                        poly,
                        prep.roof_y,
                        ridge_lift,
                        overhang,
                        u_axis,
                        v_axis,
                        v_min,
                        v_max,
                        &mut upper_walls,
                        &mut roof,
                    );
                }
                RoofShapeKind::Hipped => {
                    emit_hipped_roof(
                        poly,
                        prep.centroid,
                        prep.roof_y,
                        ridge_lift,
                        overhang,
                        &mut roof,
                    );
                }
                RoofShapeKind::Pyramidal => {
                    emit_pyramidal_roof(
                        poly,
                        prep.centroid,
                        prep.roof_y,
                        ridge_lift,
                        overhang,
                        &mut roof,
                    );
                }
            }

            // The eave is a real overhang: its underside is drawn, and a village roof carries a
            // chimney on half the houses, set back from the street so it reads against the sky.
            if !matches!(roof_shape, RoofShapeKind::Flat)
                && class != BuildingClass::IndustrialHall
            {
                emit_eave_soffit(poly, prep.roof_y, overhang, &mut roof);
                if (b.id.wrapping_mul(0x9e37_79b9) >> 13) % 2 == 0 {
                    let (u_axis_ridge, v_axis_ridge, u_min_r, u_max_r, v_min_r, v_max_r) =
                        footprint_obb(poly);
                    let along = u_min_r + (u_max_r - u_min_r) * 0.32;
                    let across = (v_min_r + v_max_r) * 0.5 + (v_max_r - v_min_r) * 0.12;
                    let centre = Point2::new(
                        u_axis_ridge.x * along + v_axis_ridge.x * across,
                        u_axis_ridge.z * along + v_axis_ridge.z * across,
                    );
                    let pot_h = 0.9 + 0.5 * ((b.id % 3) as f64);
                    if stands_on_roof(poly, centre, 0.35, 0.35) {
                        // From the eave up: the slope it comes out of is lower than the ridge.
                        emit_chimney(centre, prep.roof_y, ridge_lift - 0.3 + pot_h, &mut roof);
                    }
                }
            }

            if class == BuildingClass::Church
                && (aspect >= 1.35 || prep.area >= 120.0 || kind_tag.contains("tower"))
            {
                emit_church_tower(
                    prep.centroid,
                    u_axis,
                    v_axis,
                    u_min,
                    u_max,
                    minor_span,
                    prep.ground_y,
                    prep.roof_y + ridge_lift,
                    b.effective_height_m() as f64,
                    &mut walls,
                    &mut roof,
                );
            }

            // Industrial halls: street-facing rolling shutter gate + optional clerestory ribbon.
            if class == BuildingClass::IndustrialHall {
                let target_face = street_faces
                    .iter()
                    .max_by(|x, y| x.width_m.partial_cmp(&y.width_m).unwrap_or(std::cmp::Ordering::Equal))
                    .map(|f| (f.start_xz, f.end_xz, f.outward_normal, f.width_m))
                    .or(longest_wall);
                if let Some((a, c, out_n, len)) = target_face {
                    let h_wall = prep.roof_y - prep.ground_y;
                    if len >= 7.0 && h_wall >= 3.2 {
                        let gate_w = (len * 0.32).clamp(3.6, 5.2);
                        let gate_h = (h_wall * 0.76).clamp(2.8, 4.2);
                        let mid_t = 0.5;
                        let half_t = (gate_w * 0.5 / len).min(0.40);
                        let ga = a.lerp(c, mid_t - half_t) + out_n.scale(0.03);
                        let gc = a.lerp(c, mid_t + half_t) + out_n.scale(0.03);
                        let n3 = [out_n.x as f32, 0.0, out_n.z as f32];
                        let mut gate = MeshData::new(
                            format!("bldg_{}_gate", b.id),
                            "industrial_door",
                            SurfaceKind::Wall,
                            MeshMaterial::IndustrialDoor,
                            false,
                        );
                        gate.push_quad(
                            Vertex { pos: [ga.x as f32, prep.ground_y as f32, ga.z as f32], normal: n3, uv: [0.0, 0.0] },
                            Vertex { pos: [gc.x as f32, prep.ground_y as f32, gc.z as f32], normal: n3, uv: [1.0, 0.0] },
                            Vertex { pos: [gc.x as f32, (prep.ground_y + gate_h) as f32, gc.z as f32], normal: n3, uv: [1.0, 1.0] },
                            Vertex { pos: [ga.x as f32, (prep.ground_y + gate_h) as f32, ga.z as f32], normal: n3, uv: [0.0, 1.0] },
                        );
                        self.insert_mesh(prep.centroid, gate, chunk_map);
                    }
                }
                let has_clerestory = (b.id.wrapping_mul(2_654_435_761) >> 16) % 100 < 65;
                let h_wall = prep.roof_y - prep.ground_y;
                if has_clerestory && h_wall >= 3.8 {
                    if let Some((a, c, out_n, len)) = longest_wall {
                        if len >= 8.0 {
                            let ca = a.lerp(c, 0.08) + out_n.scale(0.025);
                            let cc = a.lerp(c, 0.92) + out_n.scale(0.025);
                            let y0 = prep.roof_y - 1.05;
                            let y1 = prep.roof_y - 0.35;
                            let n3 = [out_n.x as f32, 0.0, out_n.z as f32];
                            let u_rep = ((ca.dist(cc)) / 3.5).round().max(1.0) as f32;
                            let mut strip = MeshData::new(
                                format!("bldg_{}_clerestory", b.id),
                                "clerestory",
                                SurfaceKind::Wall,
                                MeshMaterial::Clerestory,
                               false,
                            );
                            strip.push_quad(
                                Vertex { pos: [ca.x as f32, y0 as f32, ca.z as f32], normal: n3, uv: [0.0, 0.0] },
                                Vertex { pos: [cc.x as f32, y0 as f32, cc.z as f32], normal: n3, uv: [u_rep, 0.0] },
                                Vertex { pos: [cc.x as f32, y1 as f32, cc.z as f32], normal: n3, uv: [u_rep, 1.0] },
                                Vertex { pos: [ca.x as f32, y1 as f32, ca.z as f32], normal: n3, uv: [0.0, 1.0] },
                            );
                            self.insert_mesh(prep.centroid, strip, chunk_map);
                        }
                    }
                }
            }

            // Town houses have no door, plinth or awning here any more: every street wall of the
            // house gets them from `emit_face_facade`, where the openings are planned together.
        }
        if !walls.is_empty() {
            self.insert_mesh(prep.centroid, walls, chunk_map);
        } else if !blind_walls.is_empty() {
            blind_walls.name = format!("bldg_{}", b.id);
            self.insert_mesh(prep.centroid, blind_walls, chunk_map);
            blind_walls = MeshData::new("", "", SurfaceKind::Wall, MeshMaterial::Plaster, false);
        }
        if !blind_walls.is_empty() {
            self.insert_mesh(prep.centroid, blind_walls, chunk_map);
        }
        if !upper_walls.is_empty() {
            self.insert_mesh(prep.centroid, upper_walls, chunk_map);
        }
        if !roof.is_empty() {
            self.insert_mesh(prep.centroid, roof, chunk_map);
        }
        let _ = terrain;
    }

    /// Clips the plot walls and the fortifications of the map into what the corridor really carries.
    /// A wall never stands at the edge of the asphalt outside a village: at sixty centimetres the
    /// mirror of a car going past is inside the stones, and the verge of a country road is where a
    /// car ends up when it leaves the lane.
    fn emit_walls(
        &self,
        graph: &RoadGraph,
        is_corridor_mode: bool,
        road_spatial_grid: &RoadSpatialGrid<'_>,
        terrain: &dyn TerrainSampler,
        chunk_map: &mut BTreeMap<(i32, i32), Vec<MeshData>>,
    ) {
        if self.walls.is_empty() && self.castle_walls.is_empty() {
            return;
        }
        let all_road_segs: Vec<(Point2, Point2, f64)> = graph
            .edges
            .iter()
            .filter(|e| e.kind.is_drivable() && !e.tunnel && e.points.len() >= 2)
            .flat_map(|e| {
                let hw = f64::from(e.width_m) * 0.5;
                e.points.windows(2).map(move |w| (w[0], w[1], hw))
            })
            .collect();

        for w in &self.walls {
            if w.points.len() < 2 {
                continue;
            }
            if is_corridor_mode
                && !w
                    .points
                    .iter()
                    .any(|p| tile_near_road(p.x, p.z, p.x, p.z, 260.0, road_spatial_grid))
            {
                continue;
            }
            // A metre from the asphalt outside a village, and the width of a pavement inside it:
            // the kerb of a street is where the plot wall of a village really stands.
            let urban = w
                .points
                .get(w.points.len() / 2)
                .is_some_and(|p| point_is_urban(*p, &self.street.urban_areas));
            let clearance = if urban { 0.5 + 0.175 } else { 1.0 };
            let runs = clip_wall_against_carriageways(&w.points, w.closed, &all_road_segs, clearance);
            if runs.is_empty() {
                continue;
            }
            let mat = wall_mesh_material(w.material.as_deref());
            let mat_name = match mat {
                MeshMaterial::Concrete => "concrete",
                _ => "stone",
            };
            let mut mesh = MeshData::new(
                format!("1WALL_tapia_{}", w.id),
                mat_name,
                SurfaceKind::Wall,
                mat,
                true,
            );
            // The stone of a plot wall is the stone of a house: a dressed block is a foot wide, so
            // the tile holds two courses of them and not one.
            let tile_m = mat.uv_tile_m() * WALL_STONE_TILE_SCALE;
            crate::plot_wall::emit_plot_wall_runs(&mut mesh, &runs, 0.175, tile_m, &|x, z| {
                stitched_terrain_height(
                    x,
                    z,
                    terrain,
                    road_spatial_grid,
                    &RoadScan::at(x, z, road_spatial_grid),
                    &self.config.verge,
                )
            });
            if !mesh.is_empty() {
                let anchor = runs[0][0];
                self.insert_mesh(anchor, mesh, chunk_map);
            }
        }

        // Fortification walls: a 2 m stone curtain with a walkway and merlons. They carry physics
        // only when they stand within reach of the drivable network, as the plot walls do.
        for w in &self.castle_walls {
            if w.points.len() < 2 {
                continue;
            }
            if is_corridor_mode
                && !w
                    .points
                    .iter()
                    .any(|p| tile_near_road(p.x, p.z, p.x, p.z, 260.0, road_spatial_grid))
            {
                continue;
            }
            let half_thick = CASTLE_WALL_THICKNESS_M * 0.5;
            let runs = clip_wall_against_carriageways(
                &w.points,
                w.closed,
                &all_road_segs,
                0.5 + half_thick,
            );
            if runs.is_empty() {
                continue;
            }
            let height_m = castle_wall_height_m(w.height_m);
            let near_network = runs.iter().flatten().any(|p| {
                tile_near_road(
                    p.x,
                    p.z,
                    p.x,
                    p.z,
                    crate::landscape::ROAD_NETWORK_RADIUS_M,
                    road_spatial_grid,
                )
            });
            let name = if near_network {
                format!("1WALL_muralla_{}", w.id)
            } else {
                format!("DECOR_muralla_{}", w.id)
            };
            let mut mesh = MeshData::new(
                name,
                "stone",
                SurfaceKind::Wall,
                MeshMaterial::Stone,
                near_network,
            );
            emit_castle_wall_runs(
                &mut mesh,
                &runs,
                height_m,
                half_thick,
                MeshMaterial::Stone.uv_tile_m(),
                &|x, z| {
                    stitched_terrain_height(
                    x,
                    z,
                    terrain,
                    road_spatial_grid,
                    &RoadScan::at(x, z, road_spatial_grid),
                    &self.config.verge,
                )
                },
            );
            if !mesh.is_empty() {
                let anchor = runs[0][0];
                self.insert_mesh(anchor, mesh, chunk_map);
            }
        }
    }

    /// The sections of one way of an open world, exactly as its roadway is drawn: the way's own
    /// section, its ends refined towards the junctions and its edges sewn to the roads it meets.
    ///
    /// The AI line of an open world is built from these same sections ([`Self::ai_loop_samples`]),
    /// so the line drives on the asphalt it is drawn over instead of on a second, smoother axis.
    fn open_world_corridor_samples(
        &self,
        edge: &RoadEdge,
        elevations: &ElevationSolution,
        road_spatial_grid: &RoadSpatialGrid,
    ) -> Option<Vec<Sample3D>> {
        let pts3 = elevations.edge_points.get(edge.idx)?;
        let mut samples = build_edge_samples(
            pts3,
            edge,
            edge.width_m,
            edge.surface,
            edge.kind,
            edge.bridge || edge.layer > 0,
            edge.tunnel || edge.layer < 0,
        );
        if samples.is_empty() {
            return None;
        }
        refine_samples_near_ends(&mut samples, JUNCTION_STITCH_M, 2.0);
        if !(edge.bridge || edge.layer > 0 || edge.tunnel || edge.layer < 0) {
            stitch_to_other_roads(
                &mut samples,
                edge.idx,
                road_class(edge.kind),
                edge.width_m as f64 * 0.5,
                road_spatial_grid,
                false,
            );
        }
        Some(samples)
    }

    /// The sections of the closed walk the AI line follows, in the order it drives them.
    ///
    /// Each way is taken the way the walk drives it — backwards when the walk goes against the
    /// way's own direction — and the accumulated distances are measured again along the whole walk,
    /// so the line is one continuous metre from the spawn back to the spawn.
    fn ai_loop_samples(
        &self,
        graph: &RoadGraph,
        elevations: &ElevationSolution,
        road_spatial_grid: &RoadSpatialGrid,
    ) -> Option<Vec<Sample3D>> {
        if self.ai_loop.is_empty() {
            return None;
        }
        let mut out: Vec<Sample3D> = Vec::new();
        for step in &self.ai_loop {
            let Some(edge) = graph.edges.get(step.edge_idx) else {
                continue;
            };
            if !edge.kind.is_drivable() {
                continue;
            }
            let Some(mut samples) = self.open_world_corridor_samples(edge, elevations, road_spatial_grid)
            else {
                continue;
            };
            if !step.forward {
                reverse_samples(&mut samples);
            }
            out.extend(samples);
        }
        if out.len() < 2 {
            return None;
        }
        rebase_sample_distances(&mut out);
        Some(out)
    }

    fn compute_ai_spline(&self, samples: &[Sample3D], closed: bool, lane_m: f64) -> Vec<AiLanePoint> {
        let n = samples.len();
        if n == 0 {
            return Vec::new();
        }
        let g = 9.81;
        let mut speeds: Vec<f64> = samples
            .iter()
            .map(|s| {
                let mu = s.surface.grip_mu();
                let max_v = match s.kind {
                    HighwayKind::Raceway | HighwayKind::Motorway => 65.0,
                    HighwayKind::Primary | HighwayKind::Secondary => 50.0,
                    HighwayKind::Track => 36.0,
                    _ => 42.0,
                };
                let corner_v = (mu * g / (s.curvature.abs() + 1e-4)).sqrt();
                corner_v.min(max_v).max(AI_LOWEST_SPEED_MPS)
            })
            .collect();

        let passes = if closed { 2 } else { 1 };
        let accel = 6.5;
        let brake = 10.5;
        for _ in 0..passes {
            for i in 1..n {
                let ds = (samples[i].distance_3d - samples[i - 1].distance_3d).max(0.1);
                let v_acc = (speeds[i - 1] * speeds[i - 1] + 2.0 * accel * ds).sqrt();
                speeds[i] = speeds[i].min(v_acc);
            }
            if closed && n >= 2 {
                let ds = samples[0].pos.dist(samples[n - 1].pos).max(0.5);
                let v_acc = (speeds[n - 1] * speeds[n - 1] + 2.0 * accel * ds).sqrt();
                speeds[0] = speeds[0].min(v_acc);
            }
            for i in (0..(n - 1)).rev() {
                let ds = (samples[i + 1].distance_3d - samples[i].distance_3d).max(0.1);
                let v_brk = (speeds[i + 1] * speeds[i + 1] + 2.0 * brake * ds).sqrt();
                speeds[i] = speeds[i].min(v_brk);
            }
            if closed && n >= 2 {
                let ds = samples[0].pos.dist(samples[n - 1].pos).max(0.5);
                let v_brk = (speeds[0] * speeds[0] + 2.0 * brake * ds).sqrt();
                speeds[n - 1] = speeds[n - 1].min(v_brk);
            }
        }

        samples
            .iter()
            .enumerate()
            .map(|(i, s)| {
                let (_, _, norm) = road_edge_positions(s);
                let hw = s.width_m * 0.5;
                // El carril desvía la línea a su derecha, pero los anchos que declara siguen siendo
                // los del firme medidos desde su eje: el auditor lee una asimetría mayor que medio
                // metro como un posible cambio de manos, y el medio metro de más que la línea se
                // apunta de un lado cabe en el metro de tolerancia con el borde real del firme.
                let lane = lane_m.min(f64::from(hw) - 0.5).max(0.0) as f32;
                let pos = if lane > 0.0 {
                    let shift = s.tangent_xz.perp().scale(f64::from(lane));
                    [
                        s.pos.x as f32 + shift.x as f32,
                        s.pos.y as f32,
                        s.pos.z as f32 + shift.z as f32,
                    ]
                } else {
                    s.pos.to_f32_array()
                };
                AiLanePoint {
                    pos,
                    normal: norm,
                    dir: [s.dir_3d[0] as f32, s.dir_3d[1] as f32, s.dir_3d[2] as f32],
                    width_left: hw,
                    width_right: hw,
                    distance: s.distance_3d as f32,
                    ideal_speed: speeds[i] as f32,
                }
            })
            .collect()
    }

    fn place_tv_cameras(&self, samples: &[Sample3D], terrain: &dyn TerrainSampler) -> Vec<TvCamera> {
        if samples.len() < 2 {
            return Vec::new();
        }
        let total = samples.last().unwrap().distance_2d.max(1.0);
        let count = (total / self.config.camera_interval_m.max(50.0))
            .ceil()
            .max(1.0) as usize;
        let mut cams = Vec::with_capacity(count);
        let sight = RouteSight::new(samples);

        for i in 0..count {
            let in_p = i as f32 / count as f32;
            let out_p = (i + 1) as f32 / count as f32;
            let mid_s = ((in_p + out_p) * 0.5) as f64 * total;
            let s3 = sample_3d_at_distance(samples, mid_s);
            // The bend side comes first, but a camera planted on the uphill side of a shelf road
            // ends up inside the bank the mesher cut behind it and looks into the ground. The
            // downhill side is the one with open air over the road, so it is tried first whenever
            // its ground is clearly lower.
            let bend_side = if s3.curvature.abs() > 0.005 {
                if s3.curvature > 0.0 { -1.0 } else { 1.0 }
            } else if i % 2 == 0 {
                1.0
            } else {
                -1.0
            };
            let ground_at = |side: f64, extra: f64| -> f64 {
                let at = s3.pos.xz().add(s3.tangent_xz.perp().scale((f64::from(s3.width_m) * 0.5 + extra) * side));
                let mut highest = terrain.sample_height(at.x, at.z);
                for (ox, oz) in CAMERA_GROUND_PROBE {
                    let probe = terrain.sample_height(at.x + ox, at.z + oz);
                    if probe.is_finite() && probe > highest {
                        highest = probe;
                    }
                }
                highest
            };
            let mut sides = [bend_side, -bend_side];
            if ground_at(-bend_side, CAMERA_SIDE_M) + 0.5 < ground_at(bend_side, CAMERA_SIDE_M) {
                sides = [-bend_side, bend_side];
            }

            // Where the camera may stand and where it may look: the point beside the road that has
            // the carriageway in sight along the route, which is what a TV camera of the game does
            // and what the audit asks of it. The first combination that passes wins, and the one
            // that was always used is the last word if none does.
            let mut chosen: Option<TvCamera> = None;
            'search: for side in sides {
                for extra in [CAMERA_SIDE_M, CAMERA_SIDE_NEAR_M, CAMERA_SIDE_FAR_M] {
                    let cam_xz = s3
                        .pos
                        .xz()
                        .add(s3.tangent_xz.perp().scale((f64::from(s3.width_m) * 0.5 + extra) * side));
                    let mut terr_y = terrain.sample_height(cam_xz.x, cam_xz.z);
                    for (ox, oz) in CAMERA_GROUND_PROBE {
                        let probe = terrain.sample_height(cam_xz.x + ox, cam_xz.z + oz);
                        if probe.is_finite() && probe > terr_y {
                            terr_y = probe;
                        }
                    }
                    for aim_along in [0.0_f64, 25.0, -25.0, 55.0, -55.0] {
                        let aim_s = (mid_s + aim_along).clamp(0.0, total);
                        let aim = sample_3d_at_distance(samples, aim_s);
                        for lift in [4.5_f64, 6.5, 3.2] {
                            let cam_y = terr_y.max(s3.pos.y) + lift;
                            let dx = aim.pos.x - cam_xz.x;
                            let dy = (aim.pos.y + 0.8) - cam_y;
                            let dz = aim.pos.z - cam_xz.z;
                            let len = (dx * dx + dy * dy + dz * dz).sqrt().max(1e-6);
                            let forward = [(dx / len) as f32, (dy / len) as f32, (dz / len) as f32];
                            if !sight.reaches_road(
                                [cam_xz.x, cam_y, cam_xz.z],
                                [dx / len, dy / len, dz / len],
                            ) {
                                continue;
                            }
                            // AC's `UP` is not the world one: the view matrix comes from
                            // `FORWARD` and `UP`, and the cameras of the game's own tracks carry
                            // the two square to each other.
                            let up = camera_up(forward);
                            chosen = Some(TvCamera {
                                name: format!("CAM_{i}"),
                                position: [cam_xz.x as f32, cam_y as f32, cam_xz.z as f32],
                                forward,
                                up,
                                in_point: in_p,
                                out_point: out_p,
                            });
                            break 'search;
                        }
                    }
                }
            }
            if chosen.is_none() {
                // Nothing looks at the road: the plain camera of always, which at least stands
                // beside it and points at the pass in the middle of its stretch.
                let lateral = (f64::from(s3.width_m) * 0.5 + CAMERA_SIDE_M) * bend_side;
                let cam_xz = s3.pos.xz().add(s3.tangent_xz.perp().scale(lateral));
                let mut terr_y = terrain.sample_height(cam_xz.x, cam_xz.z);
                for (ox, oz) in CAMERA_GROUND_PROBE {
                    let probe = terrain.sample_height(cam_xz.x + ox, cam_xz.z + oz);
                    if probe.is_finite() && probe > terr_y {
                        terr_y = probe;
                    }
                }
                let cam_y = terr_y.max(s3.pos.y) + 4.5;
                let dx = s3.pos.x - cam_xz.x;
                let dy = (s3.pos.y + 0.8) - cam_y;
                let dz = s3.pos.z - cam_xz.z;
                let len = (dx * dx + dy * dy + dz * dz).sqrt().max(1e-6);
                let forward = [(dx / len) as f32, (dy / len) as f32, (dz / len) as f32];
                let up = camera_up(forward);
                chosen = Some(TvCamera {
                    name: format!("CAM_{i}"),
                    position: [cam_xz.x as f32, cam_y as f32, cam_xz.z as f32],
                    forward,
                    up,
                    in_point: in_p,
                    out_point: out_p,
                });
            }
            if let Some(camera) = chosen {
                cams.push(camera);
            }
        }
        cams
    }
}

/// Lowest speed the AI line asks of a point, in metres per second.
///
/// The corner limit `v = √(µ·g·κ)` takes a hairpin down to two or three metres per second, and a
/// line that says so is a line the AI stops on: a point close to zero is what the audit reads as
/// a broken spline. Six metres per second, twenty-one an hour, is the crawl a hand-made stage
/// leaves at its tightest corner and the floor to keep here, instead of the thirty it used to
/// leave: a hairpin taken 40 % slower is a hairpin the AI gets round.
const AI_LOWEST_SPEED_MPS: f64 = 6.0;

/// Ground offsets, in metres, sampled around a TV camera: the bank beside it can stand higher
/// than the point the camera is planted on.
const CAMERA_GROUND_PROBE: [(f64, f64); 8] = [
    (-3.0, 0.0),
    (3.0, 0.0),
    (0.0, -3.0),
    (0.0, 3.0),
    (-2.0, -2.0),
    (2.0, -2.0),
    (-2.0, 2.0),
    (2.0, 2.0),
];

/// Distance beside the carriageway edge of a TV camera, in metres: the first choice, and the two
/// others tried when the first has no sight of the road.
const CAMERA_SIDE_M: f64 = 9.0;
const CAMERA_SIDE_NEAR_M: f64 = 6.0;
const CAMERA_SIDE_FAR_M: f64 = 13.0;
/// Step and reach of the march along a camera's line of sight, in metres.
///
/// The audit marches 2 m at a time up to 200 m looking for the carriageway within three metres of
/// the line; the generator asks the same question with a coarser step, so a camera is aimed at what
/// the audit will call the road.
const CAMERA_SIGHT_STEP_M: f64 = 5.0;
const CAMERA_SIGHT_REACH_M: f64 = 200.0;
/// How far off the surface of the road a sight line may pass and still count as seeing it (m), and
/// how wide the carriageway it has to cross is read (m past each edge).
const CAMERA_SIGHT_TOLERANCE_M: f64 = 3.0;
const CAMERA_SIGHT_MARGIN_M: f64 = 1.5;

/// The route in a grid of cells, to answer "does this line of sight cross the carriageway".
///
/// A camera aimed down a straight sees the road two hundred metres ahead; one aimed at the outside
/// of a hairpin sees a bank. Asking the route itself, and not only the point the camera is aimed at,
/// is what tells the two apart.
struct RouteSight<'a> {
    samples: &'a [Sample3D],
    cells: BTreeMap<(i32, i32), Vec<u32>>,
}

impl<'a> RouteSight<'a> {
    /// Side of the cells of the grid, in metres: wider than any carriageway so the nearest sample of
    /// a point over the asphalt is in its own cell or the one next to it.
    const CELL_M: f64 = 16.0;

    fn new(samples: &'a [Sample3D]) -> Self {
        let mut cells: BTreeMap<(i32, i32), Vec<u32>> = BTreeMap::new();
        for (index, sample) in samples.iter().enumerate() {
            cells
                .entry((Self::cell(sample.pos.x), Self::cell(sample.pos.z)))
                .or_default()
                .push(index as u32);
        }
        Self { samples, cells }
    }

    fn cell(value: f64) -> i32 {
        (value / Self::CELL_M).floor() as i32
    }

    /// The sample of the route nearest to `(x, z)`, and its distance in plan.
    fn nearest(&self, x: f64, z: f64) -> Option<(&Sample3D, f64)> {
        let (cx, cz) = (Self::cell(x), Self::cell(z));
        let mut best: Option<(&Sample3D, f64)> = None;
        for ox in -1..=1 {
            for oz in -1..=1 {
                let Some(indices) = self.cells.get(&(cx + ox, cz + oz)) else {
                    continue;
                };
                for &index in indices {
                    let sample = &self.samples[index as usize];
                    let distance =
                        (sample.pos.x - x).hypot(sample.pos.z - z);
                    if best.is_none_or(|(_, closest)| distance < closest) {
                        best = Some((sample, distance));
                    }
                }
            }
        }
        best
    }

    /// Whether a line of sight from `from` along `forward` meets the carriageway within
    /// [`CAMERA_SIGHT_REACH_M`], passing within [`CAMERA_SIGHT_TOLERANCE_M`] of its height.
    fn reaches_road(&self, from: [f64; 3], forward: [f64; 3]) -> bool {
        let mut reach = CAMERA_SIGHT_STEP_M;
        while reach <= CAMERA_SIGHT_REACH_M {
            let x = from[0] + forward[0] * reach;
            let y = from[1] + forward[1] * reach;
            let z = from[2] + forward[2] * reach;
            if let Some((sample, distance)) = self.nearest(x, z) {
                let half = f64::from(sample.width_m) * 0.5 + CAMERA_SIGHT_MARGIN_M;
                if distance <= half && (y - sample.pos.y).abs() <= CAMERA_SIGHT_TOLERANCE_M {
                    return true;
                }
            }
            reach += CAMERA_SIGHT_STEP_M;
        }
        false
    }
}

/// `UP` of a camera looking along `forward`: the world one turned square to it.
///
/// AC builds the view matrix of a TV camera from `FORWARD` and `UP`; when the second is not
/// perpendicular to the first the basis is skewed and the horizon tilts.
fn camera_up(forward: [f32; 3]) -> [f32; 3] {
    let len = (forward[0] * forward[0] + forward[1] * forward[1] + forward[2] * forward[2]).sqrt();
    if len < 1e-5 {
        return [0.0, 1.0, 0.0];
    }
    let [fx, fy, fz] = [forward[0] / len, forward[1] / len, forward[2] / len];
    // world - forward · (forward · world), with world = (0, 1, 0).
    let up = [-fx * fy, 1.0 - fy * fy, -fz * fy];
    let up_len = (up[0] * up[0] + up[1] * up[1] + up[2] * up[2]).sqrt();
    if up_len < 1e-4 {
        // Looking straight up or down leaves no world "up" to lean on.
        return [0.0, 0.0, 1.0];
    }
    [up[0] / up_len, up[1] / up_len, up[2] / up_len]
}

/// Chooses the procedural/photo material for a perimeter wall (`stone` or `concrete`).
pub fn wall_mesh_material(material: Option<&str>) -> MeshMaterial {
    match material.map(|s| s.trim().to_ascii_lowercase()).as_deref() {
        Some("concrete" | "block" | "concrete_block" | "brick") => MeshMaterial::Concrete,
        _ => MeshMaterial::Stone,
    }
}

/// Clips a wall polyline into contiguous runs that keep at least `clearance_m` outside every
/// drivable carriageway edge `(a, b, half_width)`.
pub fn clip_wall_against_carriageways(
    points: &[Point2],
    closed: bool,
    road_segs: &[(Point2, Point2, f64)],
    clearance_m: f64,
) -> Vec<Vec<Point2>> {
    if points.len() < 2 {
        return Vec::new();
    }
    let already_closed = points.len() >= 3 && points.first().unwrap().dist(*points.last().unwrap()) < 1e-3;
    let open_pts = if already_closed { &points[..points.len() - 1] } else { points };
    if open_pts.len() < 2 {
        return Vec::new();
    }
    let mut w_min_x = f64::INFINITY;
    let mut w_min_z = f64::INFINITY;
    let mut w_max_x = f64::NEG_INFINITY;
    let mut w_max_z = f64::NEG_INFINITY;
    for p in open_pts {
        w_min_x = w_min_x.min(p.x);
        w_min_z = w_min_z.min(p.z);
        w_max_x = w_max_x.max(p.x);
        w_max_z = w_max_z.max(p.z);
    }
    let local_roads: Vec<(Point2, Point2, f64)> = road_segs
        .iter()
        .copied()
        .filter(|&(a, b, hw)| {
            let pad = hw + clearance_m + 1.0;
            a.x.min(b.x) - pad <= w_max_x
                && a.x.max(b.x) + pad >= w_min_x
                && a.z.min(b.z) - pad <= w_max_z
                && a.z.max(b.z) + pad >= w_min_z
        })
        .collect();

    let is_clear = |p: Point2| -> bool {
        local_roads.iter().all(|&(a, b, hw)| {
            let (d, _, _) = closest_point_on_segment(p, a, b);
            d >= hw + clearance_m
        })
    };
    let refine_cut = |mut clear_p: Point2, mut blocked_p: Point2| -> Point2 {
        for _ in 0..10 {
            let mid = clear_p.lerp(blocked_p, 0.5);
            if is_clear(mid) {
                clear_p = mid;
            } else {
                blocked_p = mid;
            }
        }
        clear_p
    };

    let edge_count = if closed { open_pts.len() } else { open_pts.len() - 1 };
    let mut samples: Vec<Point2> = Vec::new();
    for i in 0..edge_count {
        let a = open_pts[i];
        let b = open_pts[(i + 1) % open_pts.len()];
        let len = a.dist(b);
        if len < 1e-4 {
            continue;
        }
        let step = if local_roads.is_empty() { 4.0 } else { 0.25 };
        let steps = (len / step).ceil().max(1.0) as usize;
        if samples.is_empty() {
            samples.push(a);
        }
        for s in 1..=steps {
            samples.push(a.lerp(b, s as f64 / steps as f64));
        }
    }
    if samples.len() < 2 {
        return Vec::new();
    }

    let mut runs: Vec<Vec<Point2>> = Vec::new();
    let mut current: Vec<Point2> = Vec::new();
    let mut prev_pt = samples[0];
    let mut prev_clear = is_clear(prev_pt);
    if prev_clear {
        current.push(prev_pt);
    }
    for &pt in &samples[1..] {
        let curr_clear = is_clear(pt);
        match (prev_clear, curr_clear) {
            (true, true) => {
                if current.last().is_none_or(|last| last.dist(pt) > 0.05) {
                    current.push(pt);
                }
            }
            (true, false) => {
                let edge_pt = refine_cut(prev_pt, pt);
                if current.last().is_none_or(|last| last.dist(edge_pt) > 0.02) {
                    current.push(edge_pt);
                }
                if run_length(&current) >= 0.8 {
                    runs.push(std::mem::take(&mut current));
                } else {
                    current.clear();
                }
            }
            (false, true) => {
                let edge_pt = refine_cut(pt, prev_pt);
                current.push(edge_pt);
                if edge_pt.dist(pt) > 0.02 {
                    current.push(pt);
                }
            }
            (false, false) => {}
        }
        prev_pt = pt;
        prev_clear = curr_clear;
    }
    if !current.is_empty() && run_length(&current) >= 0.8 {
        runs.push(current);
    }
    // If a closed wall was cut elsewhere but remained open across its start/end vertex, merge the
    // trailing and leading runs so the start point leaves no artificial gap.
    if closed && runs.len() >= 2 {
        if let (Some(first_pt), Some(last_pt)) = (
            runs.first().and_then(|r| r.first()).copied(),
            runs.last().and_then(|r| r.last()).copied(),
        ) {
            if first_pt.dist(last_pt) < 0.05 {
                let tail = runs.pop().unwrap();
                let head = runs.remove(0);
                let mut merged = tail;
                merged.extend(head.into_iter().skip(1));
                runs.insert(0, merged);
            }
        }
    }
    runs
}

fn run_length(run: &[Point2]) -> f64 {
    run.windows(2).map(|w| w[0].dist(w[1])).sum()
}

/// Subdivides segments of a wall polyline longer than `max_step_m` so long walls follow terrain
/// undulations cleanly instead of spanning ridges or hollows.
pub(crate) fn subdivide_wall_run(pts: &[Point2], is_closed: bool, max_step_m: f64) -> Vec<Point2> {
    if pts.len() < 2 || max_step_m <= 0.1 {
        return pts.to_vec();
    }
    let seg_count = if is_closed { pts.len() } else { pts.len() - 1 };
    let mut out = Vec::with_capacity(pts.len());
    for i in 0..seg_count {
        let a = pts[i];
        let b = pts[(i + 1) % pts.len()];
        out.push(a);
        let len = a.dist(b);
        if len > max_step_m {
            let steps = (len / max_step_m).ceil() as usize;
            for k in 1..steps {
                out.push(a.lerp(b, k as f64 / steps as f64));
            }
        }
    }
    if !is_closed {
        out.push(*pts.last().unwrap());
    }
    out
}

/// Height of a fortification wall when OSM maps none: a curtain taller than a rider.
pub const CASTLE_WALL_DEFAULT_HEIGHT_M: f32 = 7.0;
/// Lowest a mapped fortification wall is drawn at: below this it stops reading as a curtain.
pub const CASTLE_WALL_MIN_HEIGHT_M: f32 = 6.0;
/// Highest a mapped fortification wall is drawn at.
pub const CASTLE_WALL_MAX_HEIGHT_M: f32 = 12.0;
/// Thickness of a fortification wall (m).
pub const CASTLE_WALL_THICKNESS_M: f64 = 2.0;
/// Distance between the centres of two merlons on a curtain walkway (m).
pub const CASTLE_WALL_MERLON_PERIOD_M: f64 = 1.5;
/// Length of one merlon along the curtain (m).
pub const CASTLE_WALL_MERLON_LEN_M: f64 = 0.7;
/// Height of one merlon above the walkway (m).
pub const CASTLE_WALL_MERLON_HEIGHT_M: f64 = 0.8;

/// Height a fortification wall is drawn at: the mapped one, kept within the range a town wall
/// plausibly reaches, or [`CASTLE_WALL_DEFAULT_HEIGHT_M`] when OSM maps none.
pub fn castle_wall_height_m(mapped_m: f32) -> f32 {
    if mapped_m > 0.5 {
        mapped_m.clamp(CASTLE_WALL_MIN_HEIGHT_M, CASTLE_WALL_MAX_HEIGHT_M)
    } else {
        CASTLE_WALL_DEFAULT_HEIGHT_M
    }
}

/// Extrudes fortification wall runs into `mesh`: a stone curtain `height_m` tall and
/// `2 * half_thick` thick, with a merlon every [`CASTLE_WALL_MERLON_PERIOD_M`] on its walkway.
pub fn emit_castle_wall_runs(
    mesh: &mut MeshData,
    runs: &[Vec<Point2>],
    height_m: f32,
    half_thick: f64,
    tile_m: f32,
    ground_fn: &dyn Fn(f64, f64) -> f64,
) {
    emit_curtain_runs(mesh, runs, height_m, half_thick, tile_m, ground_fn);
    let tile = tile_m.max(0.5);
    let half_len = CASTLE_WALL_MERLON_LEN_M * 0.5;
    for run in runs {
        if run.len() < 2 {
            continue;
        }
        let is_closed = run.len() >= 4 && run.first().unwrap().dist(*run.last().unwrap()) < 1e-3;
        let raw_pts = if is_closed { &run[..run.len() - 1] } else { run.as_slice() };
        if raw_pts.len() < 2 {
            continue;
        }
        let pts = subdivide_wall_run(raw_pts, is_closed, 4.0);
        let m = pts.len();
        let seg_count = if is_closed { m } else { m - 1 };
        // Walk the run and drop a merlon every period, starting half a merlon in so the first
        // one sits inside the run instead of hanging off its end.
        let mut next_s = half_len;
        let mut walked = 0.0_f64;
        for i in 0..seg_count {
            let j = (i + 1) % m;
            let seg_len = pts[i].dist(pts[j]);
            if seg_len < 1e-4 {
                continue;
            }
            let dir = (pts[j] - pts[i]).normalized();
            let normal = Point2::new(dir.z, -dir.x);
            while next_s <= walked + seg_len {
                let t = (next_s - walked) / seg_len;
                let c = pts[i].lerp(pts[j], t);
                let base_y = ground_fn(c.x, c.z) + f64::from(height_m);
                push_merlon(mesh, c, dir, normal, half_len, half_thick, base_y, tile);
                next_s += CASTLE_WALL_MERLON_PERIOD_M;
            }
            walked += seg_len;
        }
    }
}

/// Emits one merlon of a curtain walkway: a closed box `2 * half_len` long along `dir`,
/// `2 * half_thick` wide and [`CASTLE_WALL_MERLON_HEIGHT_M`] tall, with no bottom face.
#[allow(clippy::too_many_arguments)]
fn push_merlon(
    mesh: &mut MeshData,
    centre: Point2,
    dir: Point2,
    normal: Point2,
    half_len: f64,
    half_thick: f64,
    base_y: f64,
    tile: f32,
) {
    let top_y = base_y + CASTLE_WALL_MERLON_HEIGHT_M;
    // The four plan corners, counter-clockwise around the merlon.
    let plan = |along: f64, across: f64| {
        Point2::new(
            centre.x + dir.x * along + normal.x * across,
            centre.z + dir.z * along + normal.z * across,
        )
    };
    let p = [
        plan(-half_len, -half_thick),
        plan(half_len, -half_thick),
        plan(half_len, half_thick),
        plan(-half_len, half_thick),
    ];
    let at = |q: Point2, y: f64| [q.x as f32, y as f32, q.z as f32];
    let u = (CASTLE_WALL_MERLON_LEN_M as f32) / tile;
    let w = ((half_thick * 2.0) as f32) / tile;
    let v = (CASTLE_WALL_MERLON_HEIGHT_M as f32) / tile;
    // One vertical face per side: `(corner_a, corner_b, normal, u_span)`. The faces along `dir`
    // are as long as the merlon; the ones across it are as wide as the curtain.
    let sides = [
        (0, 1, [-normal.x, -normal.z], u),
        (1, 2, [dir.x, dir.z], w),
        (2, 3, [normal.x, normal.z], u),
        (3, 0, [-dir.x, -dir.z], w),
    ];
    for (ia, ib, n2, u_span) in sides {
        let n3 = [n2[0] as f32, 0.0, n2[1] as f32];
        mesh.push_quad(
            Vertex { pos: at(p[ia], base_y), normal: n3, uv: [0.0, 0.0] },
            Vertex { pos: at(p[ib], base_y), normal: n3, uv: [u_span, 0.0] },
            Vertex { pos: at(p[ib], top_y), normal: n3, uv: [u_span, v] },
            Vertex { pos: at(p[ia], top_y), normal: n3, uv: [0.0, v] },
        );
    }
    let up = [0.0, 1.0, 0.0];
    mesh.push_quad(
        Vertex { pos: at(p[0], top_y), normal: up, uv: [0.0, 0.0] },
        Vertex { pos: at(p[1], top_y), normal: up, uv: [u, 0.0] },
        Vertex { pos: at(p[2], top_y), normal: up, uv: [u, w] },
        Vertex { pos: at(p[3], top_y), normal: up, uv: [0.0, w] },
    );
}

/// Height of the step the top of a wall climbs by when the ground rises under it (m): a course of
/// dressed stone, so a wall on a slope reads as built and not as combed over the terrain.
const WALL_TOP_STEP_M: f64 = 0.5;

/// Extrudes the runs of a fortification curtain (`height_m` above ground, `0.45 m` foundation
/// skirt below) into `mesh`.
///
/// The top of a run is not combed over the terrain: it is levelled in whole steps of
/// [`WALL_TOP_STEP_M`], so a wall on a slope reads as a wall built in courses and not as the ridge
/// of earth the ground draws under it.
fn emit_curtain_runs(
    mesh: &mut MeshData,
    runs: &[Vec<Point2>],
    height_m: f32,
    half_thick: f64,
    tile_m: f32,
    ground_fn: &dyn Fn(f64, f64) -> f64,
) {
    const MAX_WALL_STEP_M: f64 = 4.0;
    let tile = tile_m.max(0.5);
    let skirt = 0.45_f64;
    let v_top = (height_m + skirt as f32) / tile;
    let top_u_v = (half_thick as f32 * 2.0) / tile;

    for run in runs {
        if run.len() < 2 {
            continue;
        }
        let is_closed = run.len() >= 4 && run.first().unwrap().dist(*run.last().unwrap()) < 1e-3;
        let raw_pts = if is_closed { &run[..run.len() - 1] } else { run.as_slice() };
        if raw_pts.len() < 2 {
            continue;
        }
        let pts = subdivide_wall_run(raw_pts, is_closed, MAX_WALL_STEP_M);
        let m = pts.len();
        // The level the run has reached so far: it only ever steps up.
        let mut level = f64::NEG_INFINITY;

        let mut left_pts = Vec::with_capacity(m);
        let mut right_pts = Vec::with_capacity(m);
        let mut y_bots = Vec::with_capacity(m);
        let mut y_tops = Vec::with_capacity(m);

        for i in 0..m {
            let t_prev = if is_closed || i > 0 {
                (pts[i] - pts[(i + m - 1) % m]).normalized()
            } else {
                (pts[1] - pts[0]).normalized()
            };
            let t_next = if is_closed || i + 1 < m {
                (pts[(i + 1) % m] - pts[i]).normalized()
            } else {
                t_prev
            };
            let n_prev = Point2::new(t_prev.z, -t_prev.x);
            let n_next = Point2::new(t_next.z, -t_next.x);
            let sum = n_prev + n_next;
            let miter = if sum.norm() < 1e-4 { n_next } else { sum.normalized() };
            let scale = (1.0 / miter.dot(n_next).max(0.5)).min(2.0);
            left_pts.push(pts[i] + miter.scale(half_thick * scale));
            right_pts.push(pts[i] - miter.scale(half_thick * scale));
            let gy = ground_fn(pts[i].x, pts[i].z);
            y_bots.push((gy - skirt) as f32);
            // The top of a wall is levelled: it follows the slope with its footing and keeps its
            // course level, stepping up by whole stones when the ground leaves it no room. Combing
            // the top over every wave of the terrain turns a wall into a ridge of earth.
            let need = gy + f64::from(height_m);
            if level == f64::NEG_INFINITY {
                // The first course sits at the height of the wall over the ground it starts on.
                level = need;
            } else if need > level {
                // The next course is the lowest whole step that clears that ground.
                level += ((need - level) / WALL_TOP_STEP_M).ceil() * WALL_TOP_STEP_M;
            }
            y_tops.push(level as f32);
        }

        let seg_count = if is_closed { m } else { m - 1 };
        let mut cum_u = 0.0_f32;
        for i in 0..seg_count {
            let j = (i + 1) % m;
            let seg_len = pts[i].dist(pts[j]);
            if seg_len < 1e-4 {
                continue;
            }
            let du = (seg_len as f32) / tile;
            let u0 = cum_u;
            let u1 = cum_u + du;
            cum_u = u1;

            let dir = (pts[j] - pts[i]).normalized();
            let nl = [dir.z as f32, 0.0, -dir.x as f32];
            let nr = [-nl[0], 0.0, -nl[2]];
            let (li, lj) = (left_pts[i], left_pts[j]);
            let (ri, rj) = (right_pts[i], right_pts[j]);

            mesh.push_quad(
                Vertex { pos: [li.x as f32, y_bots[i], li.z as f32], normal: nl, uv: [u0, 0.0] },
                Vertex { pos: [lj.x as f32, y_bots[j], lj.z as f32], normal: nl, uv: [u1, 0.0] },
                Vertex { pos: [lj.x as f32, y_tops[j], lj.z as f32], normal: nl, uv: [u1, v_top] },
                Vertex { pos: [li.x as f32, y_tops[i], li.z as f32], normal: nl, uv: [u0, v_top] },
            );
            mesh.push_quad(
                Vertex { pos: [rj.x as f32, y_bots[j], rj.z as f32], normal: nr, uv: [u0, 0.0] },
                Vertex { pos: [ri.x as f32, y_bots[i], ri.z as f32], normal: nr, uv: [u1, 0.0] },
                Vertex { pos: [ri.x as f32, y_tops[i], ri.z as f32], normal: nr, uv: [u1, v_top] },
                Vertex { pos: [rj.x as f32, y_tops[j], rj.z as f32], normal: nr, uv: [u0, v_top] },
            );
            mesh.push_quad(
                Vertex { pos: [li.x as f32, y_tops[i], li.z as f32], normal: [0.0, 1.0, 0.0], uv: [u0, 0.0] },
                Vertex { pos: [lj.x as f32, y_tops[j], lj.z as f32], normal: [0.0, 1.0, 0.0], uv: [u1, 0.0] },
                Vertex { pos: [rj.x as f32, y_tops[j], rj.z as f32], normal: [0.0, 1.0, 0.0], uv: [u1, top_u_v] },
                Vertex { pos: [ri.x as f32, y_tops[i], ri.z as f32], normal: [0.0, 1.0, 0.0], uv: [u0, top_u_v] },
            );
        }

        if !is_closed {
            let d0 = (pts[1] - pts[0]).normalized();
            let n_start = [-d0.x as f32, 0.0, -d0.z as f32];
            mesh.push_quad(
                Vertex { pos: [right_pts[0].x as f32, y_bots[0], right_pts[0].z as f32], normal: n_start, uv: [0.0, 0.0] },
                Vertex { pos: [left_pts[0].x as f32, y_bots[0], left_pts[0].z as f32], normal: n_start, uv: [top_u_v, 0.0] },
                Vertex { pos: [left_pts[0].x as f32, y_tops[0], left_pts[0].z as f32], normal: n_start, uv: [top_u_v, v_top] },
                Vertex { pos: [right_pts[0].x as f32, y_tops[0], right_pts[0].z as f32], normal: n_start, uv: [0.0, v_top] },
            );
            let d1 = (pts[m - 1] - pts[m - 2]).normalized();
            let n_end = [d1.x as f32, 0.0, d1.z as f32];
            let last = m - 1;
            mesh.push_quad(
                Vertex { pos: [left_pts[last].x as f32, y_bots[last], left_pts[last].z as f32], normal: n_end, uv: [0.0, 0.0] },
                Vertex { pos: [right_pts[last].x as f32, y_bots[last], right_pts[last].z as f32], normal: n_end, uv: [top_u_v, 0.0] },
                Vertex { pos: [right_pts[last].x as f32, y_tops[last], right_pts[last].z as f32], normal: n_end, uv: [top_u_v, v_top] },
                Vertex { pos: [left_pts[last].x as f32, y_tops[last], left_pts[last].z as f32], normal: n_end, uv: [0.0, v_top] },
            );
        }
    }
}

#[derive(Debug, Clone)]
struct Sample3D {
    pos: Point3,
    edge_idx: usize,
    /// OSM way id of the source road (`RoadInput::id`), used to look up street annotations.
    way_id: u64,
    lanes: u8,
    oneway: bool,
    tangent_xz: Point2,
    dir_3d: [f64; 3],
    distance_2d: f64,
    distance_3d: f64,
    width_m: f32,
    has_explicit_width: bool,
    surface: RoadSurfaceType,
    kind: HighwayKind,
    curvature: f64,
    crest_curvature: f64,
    bank_rad: f64,
    /// Corrección de altura del borde izquierdo/derecho respecto del perfil de la sección (m).
    /// Solo se usa para coser la calzada a la superficie de la vía con la que se solapa.
    edge_lift_l: f64,
    edge_lift_r: f64,
    is_bridge: bool,
    /// How the tags of this road say its bridge span is held up (only meaningful with is_bridge).
    bridge_structure: BridgeStructure,
    is_tunnel: bool,
}

/// Sidewalk presence per side: explicit `sidewalk=*` tags win; untagged roads only grow
/// automatic sidewalks when they are urban residential/living streets (never travesías or
/// service lanes without declared curbs), and not on a side where an on-street parking lane takes
/// the space along the kerb.
pub fn sidewalk_sides(tags: &RoadStreetTags, kind: HighwayKind, urban: bool) -> (bool, bool) {
    let default_urban = urban && kind == HighwayKind::Residential && !tags.is_service;
    // A side tagged for parking along the kerb has no sidewalk there: real streets are
    // asymmetric, with the pavement on one side and the parked cars on the other, or neither.
    let parked = |left: bool| {
        tags.parking_lane(left)
            .is_some_and(|lane| lane.carriageway_width_m() > 0.0)
    };
    (
        tags.has_sidewalk(true)
            .unwrap_or(default_urban && !parked(true)),
        tags.has_sidewalk(false)
            .unwrap_or(default_urban && !parked(false)),
    )
}

/// Sidewalk width from `sidewalk:width`, defaulting to 1.8 m (2.5 m on Primary/Secondary).
pub fn sidewalk_width_for(tags: &RoadStreetTags, kind: HighwayKind, left: bool) -> f64 {
    tags.sidewalk_width_m(left).map(f64::from).unwrap_or(
        match kind {
            HighwayKind::Primary | HighwayKind::Secondary => 2.5,
            _ => 1.8,
        },
    )
}

/// Whether `p` falls inside a built-up area ring. A road through the fields is not urban however
/// many houses stand near it, so it grows neither sidewalks nor kerbs, and a road that only
/// crosses a village keeps its sidewalks to that stretch.
pub fn point_is_urban(p: Point2, areas: &[Vec<Point2>]) -> bool {
    areas
        .iter()
        .any(|ring| crate::water::point_in_ring(p.x, p.z, ring))
}

#[allow(clippy::too_many_arguments)]
fn build_edge_samples(
    pts3_in: &[Point3],
    edge: &RoadEdge,
    width_m: f32,
    surface: RoadSurfaceType,
    kind: HighwayKind,
    is_bridge: bool,
    is_tunnel: bool,
) -> Vec<Sample3D> {
    if pts3_in.len() < 2 {
        return Vec::new();
    }
    // 2-pass Quadratic Bezier corner-cutting fillet on sharp bends (> ~10 deg) so ribbons never fold
    let mut base_pts = pts3_in.to_vec();
    for _pass in 0..2 {
        if base_pts.len() < 3 {
            break;
        }
        let mut next_pts = Vec::with_capacity(base_pts.len() * 2);
        next_pts.push(base_pts[0]);
        for i in 1..(base_pts.len() - 1) {
            let p_prev = base_pts[i - 1];
            let p_curr = base_pts[i];
            let p_next = base_pts[i + 1];
            let d_prev = p_prev.xz().dist(p_curr.xz());
            let d_next = p_curr.xz().dist(p_next.xz());
            if d_prev < 0.2 || d_next < 0.2 {
                next_pts.push(p_curr);
                continue;
            }
            let t_in = (p_curr.xz() - p_prev.xz()).normalized();
            let t_out = (p_next.xz() - p_curr.xz()).normalized();
            if t_in.dot(t_out) < 0.985 {
                let cut_in = (0.38 * d_prev).min(12.0);
                let cut_out = (0.38 * d_next).min(12.0);
                let u_in = 1.0 - (cut_in / d_prev);
                let u_out = cut_out / d_next;
                let a = Point3::new(
                    p_prev.x + (p_curr.x - p_prev.x) * u_in,
                    p_prev.y + (p_curr.y - p_prev.y) * u_in,
                    p_prev.z + (p_curr.z - p_prev.z) * u_in,
                );
                let b = Point3::new(
                    p_curr.x + (p_next.x - p_curr.x) * u_out,
                    p_curr.y + (p_next.y - p_curr.y) * u_out,
                    p_curr.z + (p_next.z - p_curr.z) * u_out,
                );
                let mid = Point3::new(
                    0.25 * a.x + 0.5 * p_curr.x + 0.25 * b.x,
                    0.25 * a.y + 0.5 * p_curr.y + 0.25 * b.y,
                    0.25 * a.z + 0.5 * p_curr.z + 0.25 * b.z,
                );
                next_pts.push(a);
                next_pts.push(mid);
                next_pts.push(b);
            } else {
                next_pts.push(p_curr);
            }
        }
        next_pts.push(*base_pts.last().unwrap());
        base_pts = next_pts;
    }

    // Apply Centripetal Catmull-Rom curve smoothing (~4m step on curves)
    let mut pts3 = Vec::with_capacity(base_pts.len() * 2);
    let m = base_pts.len();
    for i in 0..(m - 1) {
        let p1 = base_pts[i];
        let p2 = base_pts[i + 1];
        let d1 = p1.xz().dist(p2.xz());
        if d1 < 1e-4 {
            continue;
        }
        let p0 = if i == 0 {
            Point3::new(2.0 * p1.x - p2.x, 2.0 * p1.y - p2.y, 2.0 * p1.z - p2.z)
        } else {
            base_pts[i - 1]
        };
        let p3 = if i + 2 >= m {
            Point3::new(2.0 * p2.x - p1.x, 2.0 * p2.y - p1.y, 2.0 * p2.z - p1.z)
        } else {
            base_pts[i + 2]
        };
        let t01 = (p1.xz() - p0.xz()).normalized();
        let t12 = (p2.xz() - p1.xz()).normalized();
        let t23 = (p3.xz() - p2.xz()).normalized();
        let is_curved = t01.dot(t12) < 0.9994 || t12.dot(t23) < 0.9994;
        if is_curved {
            let n_sub = (d1 / 4.0).ceil().max(2.0) as usize;
            for sub in 0..n_sub {
                let u = sub as f64 / n_sub as f64;
                pts3.push(centripetal_catmull_rom_3d(p0, p1, p2, p3, u));
            }
        } else {
            pts3.push(p1);
        }
    }
    pts3.push(*base_pts.last().unwrap());

    let n = pts3.len();
    let mut dists_2d = vec![0.0; n];
    let mut dists_3d = vec![0.0; n];
    for i in 1..n {
        dists_2d[i] = dists_2d[i - 1] + pts3[i - 1].xz().dist(pts3[i].xz());
        dists_3d[i] = dists_3d[i - 1] + pts3[i - 1].dist(pts3[i]);
    }
    let mut out = Vec::with_capacity(n);
    for i in 0..n {
        let prev = pts3[i.saturating_sub(1)];
        let next = pts3[(i + 1).min(n - 1)];
        let tan_xz = next.xz().sub(prev.xz()).normalized();
        let dx = next.x - prev.x;
        let dy = next.y - prev.y;
        let dz = next.z - prev.z;
        let l = (dx * dx + dy * dy + dz * dz).sqrt().max(1e-6);
        let curv = if i > 0 && i + 1 < n {
            let v1 = pts3[i].xz().sub(pts3[i - 1].xz());
            let v2 = pts3[i + 1].xz().sub(pts3[i].xz());
            let l1 = v1.norm();
            let l2 = v2.norm();
            if l1 > 1e-4 && l2 > 1e-4 {
                v1.cross(v2).atan2(v1.dot(v2)) / (0.5 * (l1 + l2))
            } else {
                0.0
            }
        } else {
            0.0
        };
        out.push(Sample3D {
            pos: pts3[i],
            edge_idx: edge.idx,
            way_id: edge.way_id,
            lanes: edge.lanes,
            oneway: edge.oneway,
            tangent_xz: tan_xz,
            dir_3d: [dx / l, dy / l, dz / l],
            distance_2d: dists_2d[i],
            distance_3d: dists_3d[i],
            width_m,
            has_explicit_width: edge.has_explicit_width,
            surface,
            kind,
            curvature: curv,
            crest_curvature: 0.0,
            bank_rad: peralte_rad(curv, kind),
            edge_lift_l: 0.0,
            edge_lift_r: 0.0,
            is_bridge,
            bridge_structure: if is_bridge {
                edge.bridge_structure
            } else {
                BridgeStructure::Unspecified
            },
            is_tunnel,
        });
    }
    let raw_bank: Vec<f64> = out.iter().map(|s| s.bank_rad).collect();
    let banks = smooth_peralte(&raw_bank, &dists_2d, MAX_PERALTE_GRAD_RAD_PER_M);
    for (sample, bank) in out.iter_mut().zip(banks) {
        sample.bank_rad = bank;
    }
    out
}

/// Punto del firme a `lat` metros del eje (positivo hacia `tangent_xz.perp()`), con el bombeo y
/// el peralte de su sección.
fn surface_point(s: &Sample3D, lat: f64) -> Point3 {
    let right = s.tangent_xz.perp();
    let cos_b = s.bank_rad.cos();
    let hw = (s.width_m as f64 * 0.5).max(1e-6);
    let lift = if lat < 0.0 {
        s.edge_lift_l * ((-lat) / hw).min(1.0)
    } else {
        s.edge_lift_r * (lat / hw).min(1.0)
    };
    Point3::new(
        s.pos.x + right.x * lat * cos_b,
        s.pos.y + carriageway_offset(s.bank_rad, s.oneway, lat) + lift,
        s.pos.z + right.z * lat * cos_b,
    )
}

/// Normal del firme a `lat` metros del eje, con el bombeo y el peralte de su sección.
fn surface_normal(s: &Sample3D, lat: f64) -> [f32; 3] {
    let right = s.tangent_xz.perp();
    let slope = carriageway_slope(s.bank_rad, s.oneway, lat);
    let nx = -slope * right.x;
    let nz = -slope * right.z;
    let len = (nx * nx + 1.0 + nz * nz).sqrt().max(1e-9);
    [(nx / len) as f32, (1.0 / len) as f32, (nz / len) as f32]
}

/// One station of a bionda run: the post line on the shoulder plus the directions the beam and
/// the posts are laid along.
#[derive(Debug, Clone, Copy)]
struct BiondaStation {
    /// Post line on the shoulder, where the beam is bolted.
    base: Point3,
    /// Unit lateral direction away from the carriageway.
    out: Point2,
    /// Unit direction of travel.
    fwd: Point2,
    /// Distance along the run from its first station (m).
    s: f64,
}

/// The two barriers the corridor lays: the steel bionda of a paved road and the stone parapet of
/// an unpaved track.
///
/// They are not interchangeable. The bionda is bolted to a paved shoulder that a dirt track does
/// not have, and its beam ramps down over eight metres at each end; the parapet is masonry bedded
/// into the verge, a knee high, and it is the containment an alpine or forest track really has.
/// What they do share is the line they stand on and the rule that decides where that line is free.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum BarrierKind {
    Bionda,
    Parapet,
}

impl BarrierKind {
    /// Whether this barrier may stand beside a way of `kind` at all.
    fn belongs_to(self, kind: HighwayKind) -> bool {
        match self {
            // A beam across a dirt track, a footway or a circuit does not exist.
            Self::Bionda => !matches!(
                kind,
                HighwayKind::Track | HighwayKind::Footway | HighwayKind::Raceway
            ),
            Self::Parapet => kind == HighwayKind::Track,
        }
    }

    /// Clearance kept between a terminal and the mouth of a junction (m).
    fn junction_clearance_m(self) -> f64 {
        match self {
            Self::Bionda => BIONDA_JUNCTION_CLEAR_M,
            Self::Parapet => PARAPET_JUNCTION_CLEAR_M,
        }
    }
}

/// Whether the barrier line may exist beyond `side` of `sample` at all, whatever the ground does.
///
/// A barrier is a continuous wall: where one would cut a way in, it does not start. This covers the
/// town street that the kerb and the facade already protect, the ways the barrier does not belong
/// to, the mouth of a junction, the access of a farm and the platform of a stop.
#[allow(clippy::too_many_arguments)]
fn barrier_line_is_clear(
    sample: &Sample3D,
    side: f64,
    barrier: BarrierKind,
    road_grid: &RoadSpatialGrid<'_>,
    junction_nodes: &[(Point2, f64)],
    platforms: &[PlatformSpec],
    urban_areas: &[Vec<Point2>],
) -> bool {
    // In town the protection is the kerb and the facade: a barrier across a street with a sidewalk
    // does not exist.
    if sample.kind.is_urban()
        || !barrier.belongs_to(sample.kind)
        || point_is_urban(sample.pos.xz(), urban_areas)
    {
        return false;
    }
    let half = sample.width_m as f64 * 0.5;
    let right = sample.tangent_xz.perp();
    let edge = surface_point(sample, side * half);
    let line = Point2::new(
        edge.x + right.x * side * BIONDA_EDGE_OFFSET_M,
        edge.z + right.z * side * BIONDA_EDGE_OFFSET_M,
    );
    // Neither a junction mouth nor an access: the barrier never cuts the way in.
    far_from_all_junctions(line, line, junction_nodes, barrier.junction_clearance_m())
        && !near_same_level_road(line, sample.edge_idx, sample.pos.y, road_grid, 1.0)
        && !point_in_any_platform(line, platforms, 1.0)
}

/// Joins the runs of one side of one barrier: two systems less than [`BIONDA_RUN_JOIN_GAP_M`]
/// apart become one continuous run, and the ground between them is filled only where the barrier
/// line is clear (OC 35/2014 §6.1.4).
#[allow(clippy::too_many_arguments)]
fn join_barrier_runs(
    need: &mut [bool],
    samples: &[Sample3D],
    seg_is_bridge: &[bool],
    side: f64,
    barrier: BarrierKind,
    road_grid: &RoadSpatialGrid<'_>,
    junction_nodes: &[(Point2, f64)],
    platforms: &[PlatformSpec],
    urban_areas: &[Vec<Point2>],
) {
    let join = BIONDA_RUN_JOIN_GAP_M;
    let seg_count = need.len();
    let mut last_needed: Option<usize> = None;
    for i in 0..seg_count {
        if !need[i] {
            continue;
        }
        if let Some(previous) = last_needed {
            let gap = samples[i].distance_2d - samples[previous].distance_2d;
            if gap > 0.0 && gap < join {
                for j in (previous + 1)..i {
                    if seg_is_bridge[j] || samples[j].is_bridge || samples[j].is_tunnel {
                        continue;
                    }
                    need[j] = barrier_line_is_clear(
                        &samples[j],
                        side,
                        barrier,
                        road_grid,
                        junction_nodes,
                        platforms,
                        urban_areas,
                    );
                }
            }
        }
        last_needed = Some(i);
    }
}

/// Whether a bionda goes on `side` of `sample`, decided from the road and the ground beside it.
///
/// The criteria are those of the `Norma 3.1-IC` for safety barriers at the scale this generator
/// can measure: the drop beside the shoulder, a verge steeper than 1:3, a channel running below
/// the road, a second carriageway at a lower level, and the outer side of a tight bend.
#[allow(clippy::too_many_arguments)]
fn bionda_wanted_on_side(
    sample: &Sample3D,
    curvature: f64,
    side: f64,
    drop_threshold_m: f64,
    terrain: &dyn TerrainSampler,
    water: Option<&WaterPlan>,
    road_grid: &RoadSpatialGrid<'_>,
    verge: &VergeConfig,
    junction_nodes: &[(Point2, f64)],
    platforms: &[PlatformSpec],
    urban_areas: &[Vec<Point2>],
) -> bool {
    if !barrier_line_is_clear(
        sample,
        side,
        BarrierKind::Bionda,
        road_grid,
        junction_nodes,
        platforms,
        urban_areas,
    ) {
        return false;
    }
    let half = sample.width_m as f64 * 0.5;
    let right = sample.tangent_xz.perp();
    let edge = surface_point(sample, side * half);
    let at = |d: f64| Point2::new(edge.x + right.x * side * d, edge.z + right.z * side * d);
    let line = at(BIONDA_EDGE_OFFSET_M);
    // The terrace beside the shoulder, measured where the barrier stands guard and on the ground
    // the generator is going to mesh, not on the DEM: the stitched verge carries the widened
    // embankment, and on it the drop is what the driver sees. A single probe distance misses the
    // terraplén that starts a little further out, so the worst point of the band decides.
    if drop_beside_edge(sample, side, terrain, road_grid, verge) >= drop_threshold_m {
        return true;
    }
    // A natural hillside steeper than 1:3 over the first two meters of the verge. This one is
    // read on the terrain and not on the mesh on purpose: the talud the generator draws is always
    // steeper than 1:3, so asking the mesh here would put a barrier on every embankment of half a
    // meter.
    let near = at(2.0);
    if (edge.y - terrain.sample_height(near.x, near.z)) / 2.0 >= BIONDA_SIDE_SLOPE {
        return true;
    }
    // A channel or a ravine below the road: the barrier runs along the edge of the cutting.
    let water_probe = at(BIONDA_DROP_PROBE_M);
    if water
        .and_then(|plan| plan.level_at(water_probe.x, water_probe.z))
        .is_some_and(|level| level + 1.0 < edge.y)
    {
        return true;
    }
    // Two carriageways running parallel at different levels: the drop side carries the barrier.
    if near_lower_road(line, sample.edge_idx, edge.y, road_grid, 2.5) {
        return true;
    }
    // The outer side of a tight bend. The curvature of the generator is positive turning right, so
    // the outside of a right-hander is its left side. The bank of a cutting is not protected by a
    // beam: on the uphill side of a road on a slope there is nothing to fall into, and the outside
    // of the bend is often the mountain itself.
    let outer = if curvature > 0.0 { -1.0 } else { 1.0 };
    outer * side > 0.0
        && curvature.abs() > 1.0 / BIONDA_CURVE_RADIUS_M
        && rise_beside_edge(sample, side, terrain, road_grid, verge) < BIONDA_UPHILL_RISE_M
        && matches!(
            sample.kind,
            HighwayKind::Motorway
                | HighwayKind::Primary
                | HighwayKind::Secondary
                | HighwayKind::Tertiary
                | HighwayKind::Unclassified
        )
}

/// How far the ground falls away beside one side of `sample`, in metres: the worst point of the
/// band the barriers probe, measured on the ground the generator is going to mesh and not on the
/// DEM. The stitched verge carries the widened embankment, and on it the drop is what the driver
/// sees; a single probe distance would miss the terraplén that starts a little further out.
fn drop_beside_edge(
    sample: &Sample3D,
    side: f64,
    terrain: &dyn TerrainSampler,
    road_grid: &RoadSpatialGrid<'_>,
    verge: &VergeConfig,
) -> f64 {
    let half = sample.width_m as f64 * 0.5;
    let right = sample.tangent_xz.perp();
    let edge = surface_point(sample, side * half);
    let mut lowest = f64::INFINITY;
    for distance in BIONDA_DROP_PROBE_BAND_M {
        let x = edge.x + right.x * side * distance;
        let z = edge.z + right.z * side * distance;
        let meshed = stitched_terrain_height(
            x,
            z,
            terrain,
            road_grid,
            &RoadScan::at(x, z, road_grid),
            verge,
        );
        lowest = lowest.min(meshed);
    }
    edge.y - lowest
}

/// How far the ground beside `side` of `sample` stands above the edge of the asphalt, in metres:
/// the bank of a cutting, the uphill side of a road laid on a slope. It is the same meshed ground
/// and the same probe band as [`drop_beside_edge`], at its first station.
fn rise_beside_edge(
    sample: &Sample3D,
    side: f64,
    terrain: &dyn TerrainSampler,
    road_grid: &RoadSpatialGrid<'_>,
    verge: &VergeConfig,
) -> f64 {
    let half = sample.width_m as f64 * 0.5;
    let right = sample.tangent_xz.perp();
    let edge = surface_point(sample, side * half);
    let distance = BIONDA_DROP_PROBE_BAND_M[0];
    let x = edge.x + right.x * side * distance;
    let z = edge.z + right.z * side * distance;
    let meshed = stitched_terrain_height(
        x,
        z,
        terrain,
        road_grid,
        &RoadScan::at(x, z, road_grid),
        verge,
    );
    meshed - edge.y
}

/// Whether the stone parapet of an unpaved track goes on `side` of `sample`.
///
/// A track is protected for one reason only: the ground beside it falls away. It has no paved
/// shoulder to bolt a beam to, and its bends are almost all tighter than the 150 m of the bionda's
/// curve rule, so letting the bend decide would wall the outside of every corner of a mountain
/// track. What is protected is the fall, measured in the same band the bionda probes and against
/// the same `terraplén` of the OC 35/2014 (`drop_threshold_m`): a slope that leaves three metres
/// inside nine of the edge is steeper than 1:3, and that is a bank, not a hillside. A ravine below
/// the track is a fall of the ground like any other, and the band already sees it.
#[allow(clippy::too_many_arguments)]
fn parapet_wanted_on_side(
    sample: &Sample3D,
    side: f64,
    drop_threshold_m: f64,
    terrain: &dyn TerrainSampler,
    road_grid: &RoadSpatialGrid<'_>,
    verge: &VergeConfig,
    junction_nodes: &[(Point2, f64)],
    platforms: &[PlatformSpec],
    urban_areas: &[Vec<Point2>],
) -> bool {
    if !barrier_line_is_clear(
        sample,
        side,
        BarrierKind::Parapet,
        road_grid,
        junction_nodes,
        platforms,
        urban_areas,
    ) {
        return false;
    }
    drop_beside_edge(sample, side, terrain, road_grid, verge) >= drop_threshold_m
}

/// Stations of one bionda run: the samples from `start` to `end + 1` pushed out to the post line.
fn bionda_stations(samples: &[Sample3D], start: usize, end: usize, side: f64) -> Vec<BiondaStation> {
    let mut out = Vec::with_capacity(end - start + 2);
    let mut travelled = 0.0;
    let mut prev: Option<Point2> = None;
    for sample in samples.iter().take(end + 2).skip(start) {
        let half = sample.width_m as f64 * 0.5;
        let right = sample.tangent_xz.perp();
        // The outer edge of the shoulder sits 8 cm below the asphalt: it falls towards the ditch.
        let edge = surface_point(sample, side * half);
        let base = Point3::new(
            edge.x + right.x * side * BIONDA_EDGE_OFFSET_M,
            edge.y - 0.08,
            edge.z + right.z * side * BIONDA_EDGE_OFFSET_M,
        );
        if let Some(p) = prev {
            travelled += p.dist(base.xz());
        }
        prev = Some(base.xz());
        out.push(BiondaStation {
            base,
            out: Point2::new(right.x * side, right.z * side),
            fwd: sample.tangent_xz,
            s: travelled,
        });
    }
    out
}

/// Segments of one side whose edge is marked by a run of barrier, as opposed to the stubs a
/// flickering terrain probe leaves behind.
///
/// The run is measured along the corridor, from its first station to the last, and only a run of at
/// least `min_run_m` takes the place of the edge post. Everything shorter is a knoll, a ditch mouth
/// or a metre of bench and stays what it is: a stub of beam beside a post that keeps standing.
pub fn barrier_marks_edge(
    need: &[bool],
    distance_m: impl Fn(usize) -> f64,
    min_run_m: f64,
) -> Vec<bool> {
    let mut marked = vec![false; need.len()];
    let mut index = 0;
    while index < need.len() {
        if !need[index] {
            index += 1;
            continue;
        }
        let start = index;
        while index + 1 < need.len() && need[index + 1] {
            index += 1;
        }
        let end = index;
        if distance_m(end + 1) - distance_m(start) >= min_run_m {
            for flag in marked.iter_mut().take(end + 1).skip(start) {
                *flag = true;
            }
        }
        index += 1;
    }
    marked
}

/// Emits the biondas of one corridor side from the per-segment flags: every contiguous run gets
/// one beam with ramped terminals and a post every 4 m.
fn emit_biondas(
    need: &[bool],
    parapets: &[bool],
    samples: &[Sample3D],
    side: f64,
    beam: &mut MeshData,
    collider: &mut MeshData,
    posts: &mut MeshData,
) -> BarrierReport {
    let mut report = BarrierReport::default();
    let mut i = 0;
    while i < need.len() {
        if !need[i] {
            i += 1;
            continue;
        }
        let start = i;
        while i + 1 < need.len() && need[i + 1] {
            i += 1;
        }
        let end = i;
        let mut stations = bionda_stations(samples, start, end, side);
        // An end that runs into a bridge parapet keeps its height and closes in to it.
        let joins = [
            start > 0 && parapets[start - 1],
            end + 1 < need.len() && parapets[end + 1],
        ];
        let total = stations.last().map_or(0.0, |s| s.s);
        for station in &mut stations {
            let pull = (BIONDA_EDGE_OFFSET_M - 0.15) * bridge_approach::closing(station.s, total, joins);
            station.base.x -= station.out.x * pull;
            station.base.z -= station.out.z * pull;
        }
        let laid = emit_bionda_run(beam, posts, &stations, joins);
        if laid > 0.0 {
            emit_bionda_collider(collider, &stations, joins);
        }
        if laid > 0.0 {
            report.guardrail_m += laid;
            report.guardrail_runs += 1;
        }
        i += 1;
    }
    report
}

/// Section of the stone parapet of a track, from the post line outwards and from below the
/// shoulder up: a rubble wall with a coping that flies a few centimetres over both faces.
///
/// The points go round the section in order and the sweep closes the loop, so the profile is read
/// as a closed polygon: road face, coping, back face and the bed the wall is buried in.
const PARAPET_PROFILE: [(f64, f64); 8] = [
    (PARAPET_COPING_INSET_M, -PARAPET_FOOT_M),
    (
        PARAPET_COPING_INSET_M,
        PARAPET_HEIGHT_M - PARAPET_COPING_HEIGHT_M,
    ),
    (0.0, PARAPET_HEIGHT_M - PARAPET_COPING_HEIGHT_M),
    (0.0, PARAPET_HEIGHT_M),
    (PARAPET_THICKNESS_M, PARAPET_HEIGHT_M),
    (
        PARAPET_THICKNESS_M,
        PARAPET_HEIGHT_M - PARAPET_COPING_HEIGHT_M,
    ),
    (
        PARAPET_THICKNESS_M - PARAPET_COPING_INSET_M,
        PARAPET_HEIGHT_M - PARAPET_COPING_HEIGHT_M,
    ),
    (PARAPET_THICKNESS_M - PARAPET_COPING_INSET_M, -PARAPET_FOOT_M),
];

/// Section of the collider of a parapet: the same wall, a square block buried deep enough that a
/// car pushed down by a hard hit still meets it.
const PARAPET_COLLIDER_PROFILE: [(f64, f64); 4] = [
    (0.0, -PARAPET_COLLIDER_BURY_M),
    (0.0, PARAPET_HEIGHT_M),
    (PARAPET_THICKNESS_M, PARAPET_HEIGHT_M),
    (PARAPET_THICKNESS_M, -PARAPET_COLLIDER_BURY_M),
];

/// Emits the stone parapets of one corridor side from the per-segment flags: every contiguous run
/// gets one wall with its ends sunk into the ground.
fn emit_parapets(
    need: &[bool],
    samples: &[Sample3D],
    side: f64,
    wall: &mut MeshData,
    collider: &mut MeshData,
) -> BarrierReport {
    let mut report = BarrierReport::default();
    let mut i = 0;
    while i < need.len() {
        if !need[i] {
            i += 1;
            continue;
        }
        let start = i;
        while i + 1 < need.len() && need[i + 1] {
            i += 1;
        }
        let end = i;
        let stations = bionda_stations(samples, start, end, side);
        let laid = emit_parapet_run(wall, &stations);
        if laid > 0.0 {
            emit_parapet_collider(collider, &stations);
            report.parapet_m += laid;
            report.parapet_runs += 1;
        }
        i += 1;
    }
    report
}

/// How far the wall of a run is sunk at its terminals, and over how many metres: enough to bury it
/// in the verge, so the end of the parapet never hangs in the air (m).
const PARAPET_SINK_M: f64 = PARAPET_HEIGHT_M + 0.10;

/// Position of a station with `sink` metres taken off it, the way the terminals of a run go under.
fn parapet_base(station: &BiondaStation, sink: f64) -> Point3 {
    Point3::new(station.base.x, station.base.y - sink, station.base.z)
}

/// How far the ends of a run of length `total` are sunk at `s` metres into it (m).
fn parapet_sink_at(s: f64, total: f64) -> f64 {
    let ramp = PARAPET_RAMP_M.min(total * 0.4);
    let d = s.min(total - s);
    if d >= ramp {
        0.0
    } else {
        (1.0 - d / ramp) * PARAPET_SINK_M
    }
}

/// Emits one parapet run and returns its length in meters. A run shorter than
/// [`PARAPET_MIN_RUN_M`] draws nothing: it would be a lump of stone at the edge, not a barrier.
fn emit_parapet_run(wall: &mut MeshData, stations: &[BiondaStation]) -> f64 {
    if stations.len() < 2 {
        return 0.0;
    }
    let total = stations[stations.len() - 1].s;
    if total < PARAPET_MIN_RUN_M {
        return 0.0;
    }
    let tile = f64::from(MeshMaterial::StoneRubble.uv_tile_m());
    for pair in stations.windows(2) {
        let (a, b) = (&pair[0], &pair[1]);
        let base_a = parapet_base(a, parapet_sink_at(a.s, total));
        let base_b = parapet_base(b, parapet_sink_at(b.s, total));
        push_swept_wall(
            wall,
            base_a,
            base_b,
            a.out,
            b.out,
            [(a.s / tile) as f32, (b.s / tile) as f32],
            &PARAPET_PROFILE,
        );
    }
    total
}

/// The collider of one parapet run: a solid block from under the verge to the top of the wall,
/// flush with its road face, so a car that leans on it slides along and one that hits it at speed
/// cannot pass through. It sinks with the wall at the terminals.
fn emit_parapet_collider(mesh: &mut MeshData, stations: &[BiondaStation]) {
    if stations.len() < 2 {
        return;
    }
    let total = stations[stations.len() - 1].s;
    let tile = f64::from(MeshMaterial::StoneRubble.uv_tile_m());
    for pair in stations.windows(2) {
        let (a, b) = (&pair[0], &pair[1]);
        let base_a = parapet_base(a, parapet_sink_at(a.s, total));
        let base_b = parapet_base(b, parapet_sink_at(b.s, total));
        push_swept_wall(
            mesh,
            base_a,
            base_b,
            a.out,
            b.out,
            [(a.s / tile) as f32, (b.s / tile) as f32],
            &PARAPET_COLLIDER_PROFILE,
        );
    }
}

/// How far behind the crest of the beam its collider reaches, in meters.
pub const BIONDA_COLLIDER_DEPTH_M: f64 = 0.50;/// How far below the shoulder the collider goes, so a car pushed down by a hard hit still meets it.
pub const BIONDA_COLLIDER_BURY_M: f64 = 1.0;

/// The collider of one bionda run: a closed block whose face towards the road is one flat plane
/// at the crest of the beam, from under the shoulder to the top of the sheet. Flat, so a car that
/// leans on it slides along; thick and buried, so a side hit at speed cannot pass through it.
/// It ramps down with the beam at the terminals.
fn emit_bionda_collider(mesh: &mut MeshData, stations: &[BiondaStation], joins: [bool; 2]) {
    if stations.len() < 2 {
        return;
    }
    let total = stations[stations.len() - 1].s;
    let ramp = BIONDA_RAMP_M.min(total * BIONDA_RAMP_SHARE);
    let top_of = |s: f64| -> f64 {
        let d = bridge_approach::terminal_distance(s, total, joins);
        let full = BIONDA_BEAM_BOTTOM_M + BIONDA_BEAM_HEIGHT_M;
        if d >= ramp {
            full
        } else {
            full * (d / ramp)
        }
    };
    let bottom = -BIONDA_COLLIDER_BURY_M;
    let front_d = BIONDA_BEAM_DEPTH_M;
    let back_d = BIONDA_BEAM_DEPTH_M - BIONDA_COLLIDER_DEPTH_M;
    let v = |p: Point3, n: [f32; 3]| Vertex { pos: p.to_f32_array(), normal: n, uv: [0.0, 0.0] };
    for pair in stations.windows(2) {
        let (a, b) = (&pair[0], &pair[1]);
        let (ta, tb) = (top_of(a.s), top_of(b.s));
        let to_road = [-a.out.x as f32, 0.0, -a.out.z as f32];
        let away = [a.out.x as f32, 0.0, a.out.z as f32];
        let up = [0.0, 1.0, 0.0];
        let fa_lo = bionda_point(a, front_d, bottom);
        let fa_hi = bionda_point(a, front_d, ta);
        let fb_lo = bionda_point(b, front_d, bottom);
        let fb_hi = bionda_point(b, front_d, tb);
        let ba_lo = bionda_point(a, back_d, bottom);
        let ba_hi = bionda_point(a, back_d, ta);
        let bb_lo = bionda_point(b, back_d, bottom);
        let bb_hi = bionda_point(b, back_d, tb);
        mesh.push_quad(v(fa_lo, to_road), v(fb_lo, to_road), v(fb_hi, to_road), v(fa_hi, to_road));
        mesh.push_quad(v(ba_lo, away), v(ba_hi, away), v(bb_hi, away), v(bb_lo, away));
        mesh.push_quad(v(fa_hi, up), v(fb_hi, up), v(bb_hi, up), v(ba_hi, up));
    }
}

/// One point of the beam profile: `depth` towards the carriageway, `height` above the shoulder.
fn bionda_point(station: &BiondaStation, depth: f64, height: f64) -> Point3 {
    Point3::new(
        station.base.x - station.out.x * depth,
        station.base.y + height,
        station.base.z - station.out.z * depth,
    )
}

/// Position of `s` meters into the run: the station it falls after and the fraction towards the
/// next one.
fn bionda_station_at(stations: &[BiondaStation], s: f64) -> (usize, f64) {
    let last = stations.len().saturating_sub(2);
    let i = stations
        .windows(2)
        .position(|w| s <= w[1].s)
        .unwrap_or(last)
        .min(last);
    let span = (stations[i + 1].s - stations[i].s).max(1e-6);
    (i, ((s - stations[i].s) / span).clamp(0.0, 1.0))
}

/// Emits one bionda run (the double-wave beam with its ramped terminals and the sigma posts) and
/// returns its length in meters. A run shorter than one ramp draws nothing: it would be a bump of
/// steel instead of a barrier.
fn emit_bionda_run(
    beam: &mut MeshData,
    posts: &mut MeshData,
    stations: &[BiondaStation],
    joins: [bool; 2],
) -> f64 {
    if stations.len() < 2 {
        return 0.0;
    }
    let total = stations[stations.len() - 1].s;
    if total < BIONDA_MIN_RUN_M {
        // A stub of beam is a lump of steel beside a post that keeps standing: not worth a run.
        return 0.0;
    }
    // The terminal lowers the whole beam onto the shoulder, its top lip on the ground.
    let ramp = BIONDA_RAMP_M.min(total * BIONDA_RAMP_SHARE);
    let buried = BIONDA_BEAM_BOTTOM_M + BIONDA_BEAM_HEIGHT_M;
    let sink = |s: f64| -> f64 {
        let d = bridge_approach::terminal_distance(s, total, joins);
        if d >= ramp {
            0.0
        } else {
            (1.0 - d / ramp) * buried
        }
    };
    // W profile from the bottom lip up: (crest depth towards the road, height above the shoulder).
    const PROFILE: [(f64, f64); 5] = [
        (0.0, 0.0),
        (BIONDA_BEAM_DEPTH_M, 0.058),
        (0.0, 0.156),
        (BIONDA_BEAM_DEPTH_M, 0.254),
        (0.0, BIONDA_BEAM_HEIGHT_M),
    ];
    let tile = f64::from(MeshMaterial::Wall.uv_tile_m());
    for pair in stations.windows(2) {
        let a = &pair[0];
        let b = &pair[1];
        let sink_a = sink(a.s);
        let sink_b = sink(b.s);
        let front = [-a.out.x as f32, 0.0, -a.out.z as f32];
        let back = [a.out.x as f32, 0.0, a.out.z as f32];
        let va = (a.s / tile) as f32;
        let vb = (b.s / tile) as f32;
        for band in PROFILE.windows(2) {
            let (low_depth, low_height) = band[0];
            let (high_depth, high_height) = band[1];
            let pa = bionda_point(a, low_depth, BIONDA_BEAM_BOTTOM_M + low_height - sink_a);
            let pb = bionda_point(a, high_depth, BIONDA_BEAM_BOTTOM_M + high_height - sink_a);
            let qa = bionda_point(b, low_depth, BIONDA_BEAM_BOTTOM_M + low_height - sink_b);
            let qb = bionda_point(b, high_depth, BIONDA_BEAM_BOTTOM_M + high_height - sink_b);
            let ua = (low_height / BIONDA_BEAM_HEIGHT_M) as f32;
            let ub = (high_height / BIONDA_BEAM_HEIGHT_M) as f32;
            beam.push_quad(
                Vertex { pos: pa.to_f32_array(), normal: front, uv: [va, ua] },
                Vertex { pos: qa.to_f32_array(), normal: front, uv: [vb, ua] },
                Vertex { pos: qb.to_f32_array(), normal: front, uv: [vb, ub] },
                Vertex { pos: pb.to_f32_array(), normal: front, uv: [va, ub] },
            );
            // The sheet has two faces: from the field the barrier is seen from behind too.
            beam.push_quad(
                Vertex { pos: pa.to_f32_array(), normal: back, uv: [va, ua] },
                Vertex { pos: pb.to_f32_array(), normal: back, uv: [va, ub] },
                Vertex { pos: qb.to_f32_array(), normal: back, uv: [vb, ub] },
                Vertex { pos: qa.to_f32_array(), normal: back, uv: [vb, ua] },
            );
        }
    }
    // Posts: one every 4 m, only where the beam already stands at its full height.
    let mut s = ramp + 0.5;
    while s <= total - ramp - 0.5 {
        let (i, t) = bionda_station_at(stations, s);
        let a = &stations[i];
        let b = &stations[i + 1];
        let base = Point3::new(
            a.base.x + (b.base.x - a.base.x) * t,
            a.base.y + (b.base.y - a.base.y) * t,
            a.base.z + (b.base.z - a.base.z) * t,
        );
        let out = Point2::new(
            a.out.x + (b.out.x - a.out.x) * t,
            a.out.z + (b.out.z - a.out.z) * t,
        )
        .normalized();
        let fwd = Point2::new(
            a.fwd.x + (b.fwd.x - a.fwd.x) * t,
            a.fwd.z + (b.fwd.z - a.fwd.z) * t,
        )
        .normalized();
        push_box(
            posts,
            Point3::new(base.x + out.x * 0.07, base.y, base.z + out.z * 0.07),
            fwd,
            out,
            0.15,
            0.78,
            0.10,
        );
        s += BIONDA_POST_SPACING_M;
    }
    total
}

/// Bordes del firme (izquierdo y derecho) y normal de la sección en el eje.
///
/// La curvatura positiva gira hacia el lado de `tangent_xz.perp()`, así que el peralte baja ese
/// lado: es el interior de la curva.
fn road_edge_positions(s: &Sample3D) -> (Point3, Point3, [f32; 3]) {
    let hw = s.width_m as f64 * 0.5;
    let left = surface_point(s, -hw);
    let right = surface_point(s, hw);
    (left, right, surface_normal(s, 0.0))
}


/// Radio de una sección del borde: lo que hay que pintar entre el arcén y el terreno.
struct VergeSide {
    section: VergeSection,
    /// Altura del borde exterior del arcén.
    shoulder_y: f64,
    /// Distancia a la que el perfil corta el terreno natural (m).
    extent: f64,
    /// El talud no cabe (otra vía, un cruce): se corta con un ribazo.
    blocked: bool,
    /// Lateral unitario hacia fuera de este lado.
    right: Point2,
    /// Punto del borde exterior del arcén.
    base: Point2,
    cos_b: f64,
}

impl VergeSide {
    fn point(&self, u: f64) -> Point2 {
        Point2::new(
            self.base.x + self.right.x * u * self.cos_b,
            self.base.z + self.right.z * u * self.cos_b,
        )
    }

    fn ground_at(&self, terrain: &dyn TerrainSampler, water: Option<&WaterPlan>, u: f64) -> f64 {
        let p = self.point(u);
        scene_ground_at(p.x, p.z, terrain, water)
    }
}

/// Terrain view used when sizing water levels: caps ground under bridge decks to the clearance
/// the surface core enforces below decks so water never floats above the lowered bed.
struct UnderBridgeTerrain<'a> {
    terrain: &'a dyn TerrainSampler,
    bridges: &'a RoadSpatialGrid<'a>,
}

impl TerrainSampler for UnderBridgeTerrain<'_> {
    fn sample_height(&self, x: f64, z: f64) -> f64 {
        let raw = self.terrain.sample_height(x, z);
        match surface_road_at(x, z, self.bridges) {
            Some((bridge_y, dist, half_w)) if dist <= half_w + SHOULDER_W => {
                raw.min(bridge_y - crate::surface::output::UNDER_DECK_CLEARANCE_M)
            }
            _ => raw,
        }
    }
}

/// Altura del terreno tal como la dejará la escena en `(x, z)`: el MDT, hundido por el cauce y
/// el vaso de los lagos.
///
/// La sección del borde tiene que clasificarse contra este terreno y no contra el MDT crudo: en
/// un cauce encajado el MDT sigue viendo la orilla (y hasta el lomo que dibuja sobre el agua) y
/// la sección salía en desmonte justo donde la excavación del cauce deja el terreno dos metros
/// más abajo; la cara del talud quedaba colgando sobre el agua.
fn scene_ground_at(
    x: f64,
    z: f64,
    terrain: &dyn TerrainSampler,
    water: Option<&WaterPlan>,
) -> f64 {
    let ground = terrain.sample_height(x, z);
    match water {
        Some(plan) => plan.carve(x, z, ground),
        None => ground,
    }
}

/// Distancia máxima a la que se persigue el pie de un talud (m).
const MAX_VERGE_REACH_M: f64 = 40.0;

/// Cuánto terreno retiene la cara de un muro de contención por detrás del arcén (m).
const WALL_BACK_M: f64 = 1.0;

/// Punto del borde de la carretera a `u` metros por fuera del borde exterior del arcén.
fn verge_world(s: &Sample3D, side: f64, u: f64) -> Point2 {
    let right = s.tangent_xz.perp();
    let lat = side * (s.width_m as f64 * 0.5 + SHOULDER_W + u) * s.bank_rad.cos();
    Point2::new(s.pos.x + right.x * lat, s.pos.z + right.z * lat)
}

#[allow(clippy::too_many_arguments)]
fn verge_side(
    s: &Sample3D,
    side: f64,
    terrain: &dyn TerrainSampler,
    water: Option<&WaterPlan>,
    grid: &RoadSpatialGrid<'_>,
    junction_nodes: &[(Point2, f64)],
    platforms: &[PlatformSpec],
    cfg: &VergeConfig,
    shoulder_drop_m: f64,
) -> VergeSide {
    let hw = s.width_m as f64 * 0.5;
    let base = verge_world(s, side, 0.0);
    let perp = s.tangent_xz.perp();
    let shoulder_y =
        s.pos.y + carriageway_offset(s.bank_rad, s.oneway, side * (hw + SHOULDER_W)) - shoulder_drop_m;
    let side_ref = VergeSide {
        section: VergeSection::new(shoulder_y, shoulder_y, true, cfg),
        shoulder_y,
        extent: 0.0,
        blocked: false,
        right: Point2::new(perp.x * side, perp.z * side),
        base,
        cos_b: s.bank_rad.cos(),
    };
    let section = VergeSection::from_ground(
        shoulder_y,
        |u| side_ref.ground_at(terrain, water, u),
        true,
        cfg,
    );
    let side_ref = VergeSide { section, ..side_ref };
    let mut reach = if section.wall {
        0.0
    } else {
        let raw = section.reach(|u| side_ref.ground_at(terrain, water, u), MAX_VERGE_REACH_M);
        let fillet_k = section.fillet_max_radius_m();
        let ext = (0.5 * fillet_k / section.slope.abs().max(0.5)).min(1.0);
        (raw + ext).min(MAX_VERGE_REACH_M)
    };
    // Truncate before entering any intersecting carriageway, junction or crossing platform along
    // the march outward.
    if !section.wall && reach > 0.0 {
        let mut u = 1.0;
        while u <= reach {
            let pt = side_ref.point(u);
            if near_other_road(pt, s.edge_idx, grid, SHOULDER_W + 0.5)
                || near_junction(pt, junction_nodes, 0.75, 2.0)
                || point_in_any_platform(pt, platforms, 0.3)
            {
                reach = (u - 1.0).max(0.0);
                break;
            }
            u += 1.0;
        }
    }
    let toe = side_ref.point(reach);
    let mut blocked = near_junction(base, junction_nodes, 0.75, 2.0)
        || near_other_road(base, s.edge_idx, grid, 0.3)
        || near_other_road(toe, s.edge_idx, grid, 0.3)
        || point_in_any_platform(base, platforms, 0.3)
        || point_in_any_platform(toe, platforms, 0.3)
        || (!section.wall && reach < 0.5);
    if !blocked && reach > 0.5 {
        let steps = (reach / 2.0).ceil() as usize;
        for step in 1..steps {
            let pt = side_ref.point(reach * step as f64 / steps as f64);
            if near_other_road(pt, s.edge_idx, grid, 0.3)
                || point_in_any_platform(pt, platforms, 0.3)
            {
                blocked = true;
                break;
            }
        }
    }
    VergeSide {
        extent: if blocked { 0.0 } else { reach },
        blocked,
        ..side_ref
    }
}

/// Clamps a verge vertex height below any other road platform that overlaps `(p.x, p.z)`
/// and below any lake basin so verges never bridge across hollowed water polygons.
fn clamp_below_other_roads(
    p: Point2,
    y: f64,
    own_edge: usize,
    grid: &RoadSpatialGrid<'_>,
    water: Option<&WaterPlan>,
) -> f64 {
    let mut out = y;
    for &seg_idx in grid.candidates_at(p.x, p.z) {
        let seg = &grid.segments[seg_idx as usize];
        if seg.edge_idx == own_edge {
            continue;
        }
        let (d, t, _) = closest_point_on_segment(p, seg.a.xz(), seg.b.xz());
        if d <= seg.half_width + SHOULDER_W + 0.5 {
            let center_y = seg.a.y + (seg.b.y - seg.a.y) * t;
            let center = seg.a.xz().lerp(seg.b.xz(), t);
            let dir = seg.dir;
            let lat = p.sub(center).dot(dir.perp());
            let road_y = center_y + carriageway_offset(seg.bank_rad, seg.oneway, lat);
            out = out.min(road_y - 0.08);
        }
    }
    match water {
        Some(plan) => plan.carve_lakes(p.x, p.z, out),
        None => out,
    }
}

/// Normal de una fila del borde con pendiente `slope_u` (altura por metro hacia fuera).
fn verge_normal(s: &Sample3D, side: f64, slope_u: f64) -> [f32; 3] {
    let right = s.tangent_xz.perp();
    let nx = -side * slope_u * right.x;
    let nz = -side * slope_u * right.z;
    let len = (nx * nx + 1.0 + nz * nz).sqrt().max(1e-9);
    [(nx / len) as f32, (1.0 / len) as f32, (nz / len) as f32]
}

/// UV de un punto del mundo en la ortofoto del terreno.
///
/// `uv_bounds` es `[x_oeste, z_norte, x_este, z_sur]` en metros de la proyección local y la
/// imagen lleva el norte en la primera fila: `v = 0` es esa primera fila, la misma convención que
/// usan el `.kn5` y el visor (`flipY = false`). Equivocar el signo de `v` pone la foto del revés
/// respecto al terreno modelado.
pub fn terrain_uv(uv_bounds: [f64; 4], x: f64, z: f64) -> [f32; 2] {
    let span_x = (uv_bounds[2] - uv_bounds[0]).max(1.0);
    let span_z = (uv_bounds[3] - uv_bounds[1]).max(1.0);
    [
        ((x - uv_bounds[0]) / span_x).clamp(0.0, 1.0) as f32,
        ((z - uv_bounds[1]) / span_z).clamp(0.0, 1.0) as f32,
    ]
}

/// Cuadrilátero del borde: `(u, altura)` en la sección de salida y en la de llegada.
#[allow(clippy::too_many_arguments)]
fn push_verge_quad(
    mesh: &mut MeshData,
    sa: &Sample3D,
    sb: &Sample3D,
    side: f64,
    inner_a: (f64, f64),
    outer_a: (f64, f64),
    inner_b: (f64, f64),
    outer_b: (f64, f64),
    uv_box: [f64; 4],
) {
    let pa0 = verge_world(sa, side, inner_a.0);
    let pa1 = verge_world(sa, side, outer_a.0);
    let pb0 = verge_world(sb, side, inner_b.0);
    let pb1 = verge_world(sb, side, outer_b.0);
    let slope_a = (outer_a.1 - inner_a.1) / (outer_a.0 - inner_a.0).max(1e-3);
    let slope_b = (outer_b.1 - inner_b.1) / (outer_b.0 - inner_b.0).max(1e-3);
    // La hierba del talud se pinta con la misma ortofoto que el terreno: las UV van
    // normalizadas a su caja, igual que las de las baldosas de 1GRASS_tile.
    let uv_at = |p: Point2| -> [f32; 2] { terrain_uv(uv_box, p.x, p.z) };
    mesh.push_quad(
        Vertex {
            pos: [pa0.x as f32, inner_a.1 as f32, pa0.z as f32],
            normal: verge_normal(sa, side, slope_a),
            uv: uv_at(pa0),
        },
        Vertex {
            pos: [pa1.x as f32, outer_a.1 as f32, pa1.z as f32],
            normal: verge_normal(sa, side, slope_a),
            uv: uv_at(pa1),
        },
        Vertex {
            pos: [pb1.x as f32, outer_b.1 as f32, pb1.z as f32],
            normal: verge_normal(sb, side, slope_b),
            uv: uv_at(pb1),
        },
        Vertex {
            pos: [pb0.x as f32, inner_b.1 as f32, pb0.z as f32],
            normal: verge_normal(sb, side, slope_b),
            uv: uv_at(pb0),
        },
    );
}

/// Steep talud quad textured with along-axis and up-slope world meters so texels never stretch.
#[allow(clippy::too_many_arguments)]
fn push_verge_slope_quad(
    mesh: &mut MeshData,
    sa: &Sample3D,
    sb: &Sample3D,
    side: f64,
    inner_a: (f64, f64, f64),
    outer_a: (f64, f64, f64),
    inner_b: (f64, f64, f64),
    outer_b: (f64, f64, f64),
    tile_m: f32,
) {
    let pa0 = verge_world(sa, side, inner_a.0);
    let pa1 = verge_world(sa, side, outer_a.0);
    let pb0 = verge_world(sb, side, inner_b.0);
    let pb1 = verge_world(sb, side, outer_b.0);
    let slope_a = (outer_a.1 - inner_a.1) / (outer_a.0 - inner_a.0).max(1e-3);
    let slope_b = (outer_b.1 - inner_b.1) / (outer_b.0 - inner_b.0).max(1e-3);
    let u_a = sa.distance_3d as f32 / tile_m;
    let u_b = sb.distance_3d as f32 / tile_m;
    mesh.push_quad(
        Vertex {
            pos: [pa0.x as f32, inner_a.1 as f32, pa0.z as f32],
            normal: verge_normal(sa, side, slope_a),
            uv: [u_a, inner_a.2 as f32 / tile_m],
        },
        Vertex {
            pos: [pa1.x as f32, outer_a.1 as f32, pa1.z as f32],
            normal: verge_normal(sa, side, slope_a),
            uv: [u_a, outer_a.2 as f32 / tile_m],
        },
        Vertex {
            pos: [pb1.x as f32, outer_b.1 as f32, pb1.z as f32],
            normal: verge_normal(sb, side, slope_b),
            uv: [u_b, outer_b.2 as f32 / tile_m],
        },
        Vertex {
            pos: [pb0.x as f32, inner_b.1 as f32, pb0.z as f32],
            normal: verge_normal(sb, side, slope_b),
            uv: [u_b, inner_b.2 as f32 / tile_m],
        },
    );
}

/// Cara vertical del muro de contención: del borde del arcén al terreno, mirando a la calzada.
#[allow(clippy::too_many_arguments)]
fn push_wall_quad(
    mesh: &mut MeshData,
    sa: &Sample3D,
    sb: &Sample3D,
    side: f64,
    top_a: f64,
    top_b: f64,
    ground_a: f64,
    ground_b: f64,
    tile: f32,
    uv: [f32; 2],
) {
    let pa = verge_world(sa, side, 0.0);
    let pb = verge_world(sb, side, 0.0);
    let perp = sa.tangent_xz.perp();
    let normal = [
        (-perp.x * side) as f32,
        0.0,
        (-perp.z * side) as f32,
    ];
    // U corre a lo largo de la carretera (`uv` ya es distancia / tile) y V con la altura del
    // mundo, para que la textura siga de un tramo al siguiente. Antes el pie y la cabeza llevaban
    // la misma UV: la imagen no cambiaba en vertical y la cara salía a rayas estiradas.
    let v = |y: f64| -(y as f32) / tile;
    mesh.push_quad(
        Vertex {
            pos: [pa.x as f32, ground_a as f32, pa.z as f32],
            normal,
            uv: [uv[0], v(ground_a)],
        },
        Vertex {
            pos: [pb.x as f32, ground_b as f32, pb.z as f32],
            normal,
            uv: [uv[1], v(ground_b)],
        },
        Vertex {
            pos: [pb.x as f32, top_b as f32, pb.z as f32],
            normal,
            uv: [uv[1], v(top_b)],
        },
        Vertex {
            pos: [pa.x as f32, top_a as f32, pa.z as f32],
            normal,
            uv: [uv[0], v(top_a)],
        },
    );
}

/// Linear interpolation between two consecutive samples (positions, tangent, lane metadata).
fn lerp_sample_3d(a: &Sample3D, b: &Sample3D, t: f64) -> Sample3D {
    Sample3D {
        pos: Point3::new(
            a.pos.x + (b.pos.x - a.pos.x) * t,
            a.pos.y + (b.pos.y - a.pos.y) * t,
            a.pos.z + (b.pos.z - a.pos.z) * t,
        ),
        edge_idx: a.edge_idx,
        way_id: a.way_id,
        lanes: a.lanes,
        oneway: a.oneway,
        tangent_xz: a.tangent_xz.lerp(b.tangent_xz, t).normalized(),
        dir_3d: [
            a.dir_3d[0] + (b.dir_3d[0] - a.dir_3d[0]) * t,
            a.dir_3d[1] + (b.dir_3d[1] - a.dir_3d[1]) * t,
            a.dir_3d[2] + (b.dir_3d[2] - a.dir_3d[2]) * t,
        ],
        distance_2d: a.distance_2d + (b.distance_2d - a.distance_2d) * t,
        distance_3d: a.distance_3d + (b.distance_3d - a.distance_3d) * t,
        width_m: a.width_m + (b.width_m - a.width_m) * t as f32,
        has_explicit_width: a.has_explicit_width && b.has_explicit_width,
        surface: a.surface,
        kind: a.kind,
        curvature: a.curvature + (b.curvature - a.curvature) * t,
        crest_curvature: a.crest_curvature + (b.crest_curvature - a.crest_curvature) * t,
        bank_rad: a.bank_rad + (b.bank_rad - a.bank_rad) * t,
        edge_lift_l: a.edge_lift_l + (b.edge_lift_l - a.edge_lift_l) * t,
        edge_lift_r: a.edge_lift_r + (b.edge_lift_r - a.edge_lift_r) * t,
        is_bridge: a.is_bridge || b.is_bridge,
        bridge_structure: if a.is_bridge { a.bridge_structure } else { b.bridge_structure },
        is_tunnel: a.is_tunnel || b.is_tunnel,
    }
}

/// Afina el muestreo cerca de los dos extremos: la boca de un cruce mide pocos metros y con un
/// paso de 10 m el primer triángulo se saltaba la otra calzada, así que el cosido no tenía dónde
/// agarrarse y la junta seguía dando escalón.
fn refine_samples_near_ends(samples: &mut Vec<Sample3D>, length_m: f64, step_m: f64) {
    if samples.len() < 2 {
        return;
    }
    let first = samples[0].distance_2d;
    let last = samples[samples.len() - 1].distance_2d;
    let mut out: Vec<Sample3D> = Vec::with_capacity(samples.len());
    for w in samples.windows(2) {
        let a = &w[0];
        let b = &w[1];
        let from_start = a.distance_2d - first;
        let from_end = last - a.distance_2d;
        let span = (b.distance_2d - a.distance_2d).max(1e-6);
        let near = from_start < length_m || from_end < length_m;
        let n = if near {
            ((span / step_m.max(0.25)).ceil() as usize).max(1)
        } else {
            1
        };
        for k in 0..n {
            out.push(lerp_sample_3d(a, b, k as f64 / n as f64));
        }
    }
    if let Some(last_sample) = samples.last() {
        out.push(last_sample.clone());
    }
    *samples = out;
}

/// Las secciones de una vía recorridas al revés: el orden se invierte y el sentido de avance, la
/// tangente y el peralte cambian de signo. Es lo que necesita un recorrido que conduce una vía en
/// contra de su propio sentido.
fn reverse_samples(samples: &mut [Sample3D]) {
    samples.reverse();
    for sample in samples.iter_mut() {
        sample.tangent_xz = Point2::new(-sample.tangent_xz.x, -sample.tangent_xz.z);
        sample.dir_3d = [-sample.dir_3d[0], sample.dir_3d[1], -sample.dir_3d[2]];
        sample.curvature = -sample.curvature;
        sample.crest_curvature = -sample.crest_curvature;
        sample.bank_rad = -sample.bank_rad;
        std::mem::swap(&mut sample.edge_lift_l, &mut sample.edge_lift_r);
    }
}

/// Mide otra vez las distancias acumuladas de una lista de secciones: la primera queda en cero y
/// cada una avanza la distancia real desde la anterior, sin saltos al cambiar de vía.
fn rebase_sample_distances(samples: &mut [Sample3D]) {
    let Some(first) = samples.first().map(|sample| sample.pos) else {
        return;
    };
    let mut distance_2d = 0.0;
    let mut distance_3d = 0.0;
    samples[0].distance_2d = 0.0;
    samples[0].distance_3d = 0.0;
    let mut previous = first;
    for sample in samples.iter_mut().skip(1) {
        distance_2d += sample.pos.xz().dist(previous.xz());
        distance_3d += sample.pos.dist(previous);
        sample.distance_2d = distance_2d;
        sample.distance_3d = distance_3d;
        previous = sample.pos;
    }
}

fn sample_3d_at_distance(samples: &[Sample3D], s: f64) -> Sample3D {
    if samples.len() == 1 {
        return samples[0].clone();
    }
    let total = samples.last().unwrap().distance_2d;
    let s_clamped = s.clamp(0.0, total);
    let idx = samples
        .partition_point(|x| x.distance_2d <= s_clamped)
        .saturating_sub(1)
        .min(samples.len() - 2);
    let a = &samples[idx];
    let b = &samples[idx + 1];
    let span = (b.distance_2d - a.distance_2d).max(1e-6);
    let t = ((s_clamped - a.distance_2d) / span).clamp(0.0, 1.0);
    Sample3D {
        pos: Point3::new(
            a.pos.x + (b.pos.x - a.pos.x) * t,
            a.pos.y + (b.pos.y - a.pos.y) * t,
            a.pos.z + (b.pos.z - a.pos.z) * t,
        ),
        edge_idx: a.edge_idx,
        tangent_xz: a.tangent_xz.lerp(b.tangent_xz, t).normalized(),
        dir_3d: [
            a.dir_3d[0] + (b.dir_3d[0] - a.dir_3d[0]) * t,
            a.dir_3d[1] + (b.dir_3d[1] - a.dir_3d[1]) * t,
            a.dir_3d[2] + (b.dir_3d[2] - a.dir_3d[2]) * t,
        ],
        distance_2d: s_clamped,
        distance_3d: a.distance_3d + (b.distance_3d - a.distance_3d) * t,
        width_m: a.width_m + (b.width_m - a.width_m) * t as f32,
        has_explicit_width: a.has_explicit_width && b.has_explicit_width,
        way_id: a.way_id,
        lanes: a.lanes,
        oneway: a.oneway,
        surface: a.surface,
        kind: a.kind,
        curvature: a.curvature + (b.curvature - a.curvature) * t,
        crest_curvature: a.crest_curvature + (b.crest_curvature - a.crest_curvature) * t,
        bank_rad: a.bank_rad + (b.bank_rad - a.bank_rad) * t,
        edge_lift_l: a.edge_lift_l + (b.edge_lift_l - a.edge_lift_l) * t,
        edge_lift_r: a.edge_lift_r + (b.edge_lift_r - a.edge_lift_r) * t,
        is_bridge: a.is_bridge || b.is_bridge,
        bridge_structure: if a.is_bridge { a.bridge_structure } else { b.bridge_structure },
        is_tunnel: a.is_tunnel || b.is_tunnel,
    }
}

/// Pretil de hormigón del tablero: no un muro liso, sino un bordillo, un muro con su derrame y
/// un remate que vuela por fuera. La sección va de dentro afuera y de abajo arriba; la normal de
/// cada cara sale del barrido.
const CONCRETE_PARAPET_PROFILE: [(f64, f64); 10] = [
    (0.04, -0.15), // pie interior
    (0.04, 0.25),  // cara interior del bordillo
    (0.22, 0.25),  // asiento del bordillo
    (0.32, 0.80),  // muro con derrame
    (0.20, 0.86),  // vuelo bajo del remate
    (0.20, 0.95),  // cara interior del remate
    (0.58, 0.95),  // rasante del remate
    (0.58, 0.62),  // cara exterior del remate
    (0.32, 0.55),  // vuelo alto del muro
    (0.32, -0.15), // cara exterior
];

/// Pretil macizo de sillería: un muro de sección rectangular, apoyado plano sobre el tablero, con
/// su albardilla apenas volada. Es el pretil de una obra vieja, no la barandilla de una moderna.
const MASONRY_PARAPET_PROFILE: [(f64, f64); 6] = [
    (0.0, -0.15),
    (0.0, MASONRY_PARAPET_HEIGHT_M - 0.10),
    (0.06, MASONRY_PARAPET_HEIGHT_M - 0.10),
    (0.06, MASONRY_PARAPET_HEIGHT_M),
    (MASONRY_PARAPET_THICKNESS_M + 0.06, MASONRY_PARAPET_HEIGHT_M),
    (MASONRY_PARAPET_THICKNESS_M + 0.06, -0.15),
];

/// Pretil de hormigón de un tramo del tablero.
fn push_parapet_segment(
    mesh: &mut MeshData,
    a: Point3,
    b: Point3,
    out_a: Point2,
    out_b: Point2,
    [va, vb]: [f32; 2],
) {
    push_swept_wall(mesh, a, b, out_a, out_b, [va, vb], &CONCRETE_PARAPET_PROFILE);
}

/// Pretil de sillería de un tramo del tablero.
fn push_masonry_parapet_segment(
    mesh: &mut MeshData,
    a: Point3,
    b: Point3,
    out_a: Point2,
    out_b: Point2,
    [va, vb]: [f32; 2],
) {
    push_swept_wall(mesh, a, b, out_a, out_b, [va, vb], &MASONRY_PARAPET_PROFILE);
}

/// Barre una sección de pretil a lo largo de un tramo del borde del tablero, de `a` a `b`, con la
/// cara de fuera hacia `out_a`/`out_b` y las dos tapas en los extremos.
///
/// La normal de cada cara sale del producto vectorial de su arista con la tangente del tramo, así
/// que la misma sección vale para los dos lados de la calzada.
fn push_swept_wall(
    mesh: &mut MeshData,
    a: Point3,
    b: Point3,
    out_a: Point2,
    out_b: Point2,
    [va, vb]: [f32; 2],
    profile: &[(f64, f64)],
) {
    let seg = b.xz() - a.xz();
    if seg.norm() < 0.05 {
        return;
    }
    let t = seg.normalized();
    let point = |base: Point3, out: Point2, lat: f64, dy: f64| {
        Point3::new(base.x + out.x * lat, base.y + dy, base.z + out.z * lat)
    };
    let n = profile.len();
    let mut run = 0.0_f64;
    for i in 0..n {
        let (l0, h0) = profile[i];
        let (l1, h1) = profile[(i + 1) % n];
        let a0 = point(a, out_a, l0, h0);
        let a1 = point(a, out_a, l1, h1);
        let b0 = point(b, out_b, l0, h0);
        let b1 = point(b, out_b, l1, h1);
        let edge = [a1.x - a0.x, a1.y - a0.y, a1.z - a0.z];
        let normal = [
            (edge[1] * t.z) as f32,
            (edge[2] * t.x - edge[0] * t.z) as f32,
            (-edge[1] * t.x) as f32,
        ];
        let len = (normal[0] * normal[0] + normal[1] * normal[1] + normal[2] * normal[2]).sqrt();
        run += ((l1 - l0) * (l1 - l0) + (h1 - h0) * (h1 - h0)).sqrt();
        if len < 1e-9 {
            continue;
        }
        let normal = [normal[0] / len, normal[1] / len, normal[2] / len];
        let u = (run / 4.0) as f32;
        mesh.push_quad(
            Vertex { pos: a0.to_f32_array(), normal, uv: [u, va] },
            Vertex { pos: a1.to_f32_array(), normal, uv: [u, va] },
            Vertex { pos: b1.to_f32_array(), normal, uv: [u, vb] },
            Vertex { pos: b0.to_f32_array(), normal, uv: [u, vb] },
        );
    }
    // Tapas en los dos extremos del tramo.
    let tan_n = [t.x as f32, 0.0, t.z as f32];
    for (base, out, dir, s) in [
        (a, out_a, [-tan_n[0], 0.0, -tan_n[2]], va),
        (b, out_b, tan_n, vb),
    ] {
        let pts: Vec<Point3> = profile
            .iter()
            .map(|&(lat, dy)| point(base, out, lat, dy))
            .collect();
        for i in 1..pts.len() - 1 {
            mesh.push_tri(
                Vertex { pos: pts[0].to_f32_array(), normal: dir, uv: [0.0, s] },
                Vertex { pos: pts[i].to_f32_array(), normal: dir, uv: [1.0, s] },
                Vertex { pos: pts[i + 1].to_f32_array(), normal: dir, uv: [1.0, s] },
            );
        }
    }
}

/// One arch of a masonry span: where it springs from, along how much of the river, and how high
/// its intrados rises.
#[derive(Debug, Clone, Copy)]
struct StoneArch {
    /// Height the arch springs from: the water surface, or the bed when the channel is dry (m).
    spring_y: f64,
    /// Stations along the span where the arch begins and ends (m from the span start).
    s0: f64,
    s1: f64,
    /// Rise of the intrados from the springing to the crown (m).
    rise: f64,
}

impl StoneArch {
    /// Height of the intrados of the arch at station `s`, in meters.
    fn intrados_y(&self, s: f64) -> f64 {
        let half = 0.5 * (self.s1 - self.s0).max(1e-3);
        let k = ((s - self.s0 - half) / half).clamp(-1.0, 1.0);
        self.spring_y + self.rise * (1.0 - k * k).max(0.0).sqrt()
    }

    /// Whether station `s` lies over this opening rather than in the masonry beside it.
    fn covers(&self, s: f64) -> bool {
        (self.s0..=self.s1).contains(&s)
    }
}

/// The arches of one masonry span, laid out from one abutment to the other.
#[derive(Debug, Clone)]
struct StoneArchSpan {
    /// Stations where the arches begin and end, and where the span's solid masonry is.
    arches: Vec<StoneArch>,
    /// Length of the span these arches were laid out over (m).
    length_m: f64,
}

impl StoneArchSpan {
    /// Lays out `count` arches over a span `length_m` meters long.
    ///
    /// `spring_y` is where the arches spring from and `crown_limit` the highest point the intrados
    /// may reach. The arches are semicircles when the deck sits high enough, and flatter segmental
    /// arches when it does not: a semicircle that does not fit under the keystone is not a
    /// semicircle.
    fn new(
        length_m: f64,
        count: usize,
        spring_y: f64,
        crown_limit: f64,
        abutment_m: f64,
    ) -> Option<Self> {
        let count = count.max(1);
        let abutment = abutment_m.clamp(1.0, length_m * 0.25);
        let clear = length_m - 2.0 * abutment;
        if clear < 1.5 * count as f64 {
            return None;
        }
        let span = clear / count as f64;
        let rise = (0.5 * span).min((crown_limit - spring_y).max(0.6));
        Some(Self {
            arches: (0..count)
                .map(|i| StoneArch {
                    spring_y,
                    s0: abutment + i as f64 * span,
                    s1: abutment + (i as f64 + 1.0) * span,
                    rise,
                })
                .collect(),
            length_m,
        })
    }

    /// Height of the intrados at `s`, or `None` over solid masonry (the abutments and the spandrels
    /// between arches), where the wall reaches down to the ground.
    fn intrados_at(&self, s: f64) -> Option<f64> {
        self.arches
            .iter()
            .find(|arch| arch.covers(s))
            .map(|arch| arch.intrados_y(s))
    }
}

/// Draws the masonry of one bridge span: two spandrel walls down to the water or the ground, with
/// the arches punched through them, and the barrel vault of each arch between them.
///
/// The deck itself is not touched: this draws below it and beside it, so the drivable surface and
/// its height stay exactly as they were.
///
/// `samples` is the corridor of the bridged road, `seg_is_bridge` which of its segments are on the
/// bridge, and the meshes come in as the left wall, the right wall and the vaults.
#[allow(clippy::too_many_arguments)]
fn emit_masonry_span(
    samples: &[Sample3D],
    seg_is_bridge: &[bool],
    terrain: &dyn TerrainSampler,
    water: Option<&WaterPlan>,
    wall_l: &mut MeshData,
    wall_r: &mut MeshData,
    barrel: &mut MeshData,
) {
    let mut idx = 0usize;
    while idx < seg_is_bridge.len() {
        if !seg_is_bridge[idx] {
            idx += 1;
            continue;
        }
        let start = idx;
        while idx + 1 < seg_is_bridge.len() && seg_is_bridge[idx + 1] {
            idx += 1;
        }
        // Samples `start` and `idx + 1` bound the run: segment `idx` joins the two.
        emit_masonry_run(
            samples,
            start,
            (idx + 1).min(samples.len() - 1),
            terrain,
            water,
            wall_l,
            wall_r,
            barrel,
        );
        idx += 1;
    }
}

/// Draws one masonry run, from sample `start` to sample `end`.
#[allow(clippy::too_many_arguments)]
fn emit_masonry_run(
    samples: &[Sample3D],
    start: usize,
    end: usize,
    terrain: &dyn TerrainSampler,
    water: Option<&WaterPlan>,
    wall_l: &mut MeshData,
    wall_r: &mut MeshData,
    barrel: &mut MeshData,
) {
    if end <= start {
        return;
    }
    let a = samples[start].clone();
    let b = samples[end].clone();
    let length_m = (b.distance_2d - a.distance_2d).max(0.1);
    let mid = lerp_sample_3d(&a, &b, 0.5);

    // Where the arches spring from: the water line over a river, the bed over a dry gully.
    let bed_y = terrain.sample_height(mid.pos.x, mid.pos.z);
    let spring_y = water
        .and_then(|plan| plan.level_at(mid.pos.x, mid.pos.z))
        .unwrap_or(bed_y);
    // The vault hangs from just under the deck, which keeps its own thickness.
    let crown_limit = mid.pos.y - BRIDGE_DECK_DEPTH_M - 0.45;
    let arches = BridgeKind::arch_count(length_m);
    let Some(span) = StoneArchSpan::new(length_m, arches, spring_y, crown_limit, 2.5) else {
        return;
    };

    // Cada muro va en el borde del tablero, y sus dos caras quedan a un canto de pretil la una de
    // la otra: lo que ve el cauce y lo que ve el camino de la orilla. Entre las dos caras queda el
    // canto del muro abierto en los dos extremos del vano, que se cierra con un machón.
    let half = 0.5 * f64::from(a.width_m) + 0.05;
    let thickness = MASONRY_PARAPET_THICKNESS_M;
    let step = 0.9;
    let mut walls: [&mut MeshData; 2] = [wall_l, wall_r];
    for (mesh, side) in walls.iter_mut().zip([-1.0_f64, 1.0]) {
        // Cara de fuera, la que ven el cauce y el valle, con los arcos abiertos en ella.
        push_masonry_wall_face(mesh, &a, &b, &span, side * half, -side, step, terrain);
        // Cara de dentro, bajo el tablero, entre los dos muros.
        push_masonry_wall_face(
            mesh,
            &a,
            &b,
            &span,
            side * (half - thickness),
            side,
            step,
            terrain,
        );
        // Machón de arranque y de salida: el canto del muro cerrado de arriba abajo.
        for t_end in [0.0_f64, 1.0] {
            push_masonry_wall_end(
                mesh,
                &lerp_sample_3d(&a, &b, t_end),
                t_end == 0.0,
                side * half,
                side * (half - thickness),
                terrain,
            );
        }
    }
    push_masonry_barrels(barrel, &a, &b, &span, half - thickness, step);
}

/// One face of a spandrel wall, from the water or the ground up to under the deck.
///
/// `lat` is where the face stands across the span and `look` the side it is seen from: over an
/// arch the bottom of the face is the intrados, over solid masonry it runs down to the ground.
#[allow(clippy::too_many_arguments)]
fn push_masonry_wall_face(
    mesh: &mut MeshData,
    a: &Sample3D,
    b: &Sample3D,
    span: &StoneArchSpan,
    lat: f64,
    look: f64,
    step_m: f64,
    terrain: &dyn TerrainSampler,
) {
    let n = ((span.length_m / step_m).ceil() as usize).max(2);
    let perp = a.tangent_xz.perp();
    let normal = [(perp.x * look) as f32, 0.0, (perp.z * look) as f32];
    let tile = MeshMaterial::Stone.uv_tile_m() as f64;

    #[derive(Clone, Copy)]
    struct Station {
        s: f64,
        x: f64,
        z: f64,
        bottom: f64,
        top: f64,
    }
    // One station per sample step, plus the exact springing, crown and haunch stations of every
    // arch: with only the even steps the outline of an arch is a staircase instead of a curve.
    let mut stations: Vec<f64> = (0..=n)
        .map(|k| (k as f64 / n as f64) * span.length_m)
        .collect();
    for arch in &span.arches {
        let samples_per_arch = (((arch.s1 - arch.s0) / step_m).ceil() as usize).max(8);
        for k in 0..=samples_per_arch {
            stations.push(arch.s0 + (k as f64 / samples_per_arch as f64) * (arch.s1 - arch.s0));
        }
    }
    stations.sort_by(f64::total_cmp);
    stations.dedup_by(|a, b| (*a - *b).abs() < 1e-4);

    let station = |s: f64| -> Station {
        let t = (s / span.length_m).clamp(0.0, 1.0);
        let sample = lerp_sample_3d(a, b, t);
        let p = surface_point(&sample, lat);
        let top = sample.pos.y - BRIDGE_DECK_DEPTH_M;
        // Over solid masonry the wall reaches the ground, but never above the deck: at the two
        // ends of the span the bank is already at deck level and the masonry has no height there.
        let ground = terrain.sample_height(p.x, p.z);
        let bottom = span.intrados_at(s).unwrap_or(ground).min(top);
        Station { s, x: p.x, z: p.z, bottom, top }
    };

    let mut prev: Option<Station> = None;
    for &s in &stations {
        let here = station(s);
        if let Some(prev) = prev {
            if (here.s - prev.s).abs() < 1e-4 {
                continue;
            }
            let u0 = (prev.s / tile) as f32;
            let u1 = (here.s / tile) as f32;
            let v = |y: f64| ((y - prev.bottom) / tile) as f32;
            // The face from the ground (or the sill of the arch) up to under the deck. Its
            // bottom edge is the intrados over an opening, so the arch is a curve in the wall.
            mesh.push_quad(
                Vertex { pos: [prev.x as f32, prev.bottom as f32, prev.z as f32], normal, uv: [u0, v(prev.bottom)] },
                Vertex { pos: [here.x as f32, here.bottom as f32, here.z as f32], normal, uv: [u1, v(here.bottom)] },
                Vertex { pos: [here.x as f32, here.top as f32, here.z as f32], normal, uv: [u1, v(here.top)] },
                Vertex { pos: [prev.x as f32, prev.top as f32, prev.z as f32], normal, uv: [u0, v(prev.top)] },
            );
        }
        prev = Some(here);
    }
}

/// Cierra el canto de un muro de acompañamiento en uno de los dos extremos del vano.
///
/// Las dos caras del muro dejan entre ellas el canto de la fábrica abierto: sin esta cara, desde
/// el camino de la orilla se vería el interior hueco del puente.
fn push_masonry_wall_end(
    mesh: &mut MeshData,
    at: &Sample3D,
    at_start: bool,
    face_lat: f64,
    inside_lat: f64,
    terrain: &dyn TerrainSampler,
) {
    let top = at.pos.y - BRIDGE_DECK_DEPTH_M;
    let p_face = surface_point(at, face_lat);
    let p_in = surface_point(at, inside_lat);
    let bottom = terrain.sample_height(p_face.x, p_face.z).min(top);
    let dir = if at_start { -1.0 } else { 1.0 };
    let normal = [
        (at.tangent_xz.x * dir) as f32,
        0.0,
        (at.tangent_xz.z * dir) as f32,
    ];
    let tile = MeshMaterial::Stone.uv_tile_m() as f64;
    let v = |y: f64| ((y - bottom) / tile) as f32;
    let u1 = ((face_lat - inside_lat).abs() / tile) as f32;
    mesh.push_quad(
        Vertex { pos: [p_face.x as f32, bottom as f32, p_face.z as f32], normal, uv: [0.0, v(bottom)] },
        Vertex { pos: [p_in.x as f32, bottom as f32, p_in.z as f32], normal, uv: [u1, v(bottom)] },
        Vertex { pos: [p_in.x as f32, top as f32, p_in.z as f32], normal, uv: [u1, v(top)] },
        Vertex { pos: [p_face.x as f32, top as f32, p_face.z as f32], normal, uv: [0.0, v(top)] },
    );
}

/// Barrel vaults of a masonry span: the intrados of each arch, from one spandrel wall to the
/// other. This is the face the water sees from below, and it belongs to the deck's underside.
fn push_masonry_barrels(
    mesh: &mut MeshData,
    a: &Sample3D,
    b: &Sample3D,
    span: &StoneArchSpan,
    half_wall: f64,
    step_m: f64,
) {
    let tile = MeshMaterial::Stone.uv_tile_m() as f64;
    for arch in &span.arches {
        let n = (((arch.s1 - arch.s0) / step_m).ceil() as usize).max(2);
        let mut prev: Option<(f64, [f64; 3], [f64; 3])> = None;
        for k in 0..=n {
            let s = arch.s0 + (k as f64 / n as f64) * (arch.s1 - arch.s0);
            let sample = lerp_sample_3d(a, b, (s / span.length_m).clamp(0.0, 1.0));
            let left = surface_point(&sample, -half_wall);
            let right = surface_point(&sample, half_wall);
            let y = arch.intrados_y(s);
            let here = (s, [left.x, y, left.z], [right.x, y, right.z]);
            if let Some((ps, pl, pr)) = prev {
                let dy = (y - arch.intrados_y(ps)).abs();
                let ds = (s - ps).abs().max(1e-6);
                let slope = (dy / ds).min(4.0);
                // The intrados looks into the opening: down, and towards the axis of the arch.
                let normal = [0.0, (-1.0 / (1.0 + slope * slope).sqrt()) as f32, 0.0];
                let u0 = (ps / tile) as f32;
                let u1 = (s / tile) as f32;
                mesh.push_quad(
                    Vertex { pos: [pl[0] as f32, pl[1] as f32, pl[2] as f32], normal, uv: [u0, 0.0] },
                    Vertex { pos: [pr[0] as f32, pr[1] as f32, pr[2] as f32], normal, uv: [u0, 1.0] },
                    Vertex { pos: [here.2[0] as f32, here.2[1] as f32, here.2[2] as f32], normal, uv: [u1, 1.0] },
                    Vertex { pos: [here.1[0] as f32, here.1[1] as f32, here.1[2] as f32], normal, uv: [u1, 0.0] },
                );
            }
            prev = Some(here);
        }
    }
}

fn push_vertical_strip(
    mesh: &mut MeshData,
    bottom_a: Point3,
    bottom_b: Point3,
    height: f32,
    normal: [f32; 3],
    va: f32,
    vb: f32,
) {
    let top_a = Point3::new(bottom_a.x, bottom_a.y + height as f64, bottom_a.z);
    let top_b = Point3::new(bottom_b.x, bottom_b.y + height as f64, bottom_b.z);
    mesh.push_quad(
        Vertex { pos: bottom_a.to_f32_array(), normal, uv: [0.0, va] },
        Vertex { pos: bottom_b.to_f32_array(), normal, uv: [0.0, vb] },
        Vertex { pos: top_b.to_f32_array(), normal, uv: [1.0, vb] },
        Vertex { pos: top_a.to_f32_array(), normal, uv: [1.0, va] },
    );
}

fn push_box(
    mesh: &mut MeshData,
    base_center: Point3,
    forward: Point2,
    right: Point2,
    width: f32,
    height: f32,
    depth: f32,
) {
    let hw = width as f64 * 0.5;
    let hd = depth as f64 * 0.5;
    let h = height as f64;
    let c = base_center;
    let corner = |sx: f64, sy: f64, sz: f64| -> [f32; 3] {
        [
            (c.x + right.x * sx * hw + forward.x * sz * hd) as f32,
            (c.y + sy * h) as f32,
            (c.z + right.z * sx * hw + forward.z * sz * hd) as f32,
        ]
    };

    let faces = [
        // Front (+forward)
        ([corner(-1.0, 0.0, 1.0), corner(1.0, 0.0, 1.0), corner(1.0, 1.0, 1.0), corner(-1.0, 1.0, 1.0)], [forward.x as f32, 0.0, forward.z as f32]),
        // Back (-forward)
        ([corner(1.0, 0.0, -1.0), corner(-1.0, 0.0, -1.0), corner(-1.0, 1.0, -1.0), corner(1.0, 1.0, -1.0)], [-forward.x as f32, 0.0, -forward.z as f32]),
        // Right
        ([corner(1.0, 0.0, 1.0), corner(1.0, 0.0, -1.0), corner(1.0, 1.0, -1.0), corner(1.0, 1.0, 1.0)], [right.x as f32, 0.0, right.z as f32]),
        // Left
        ([corner(-1.0, 0.0, -1.0), corner(-1.0, 0.0, 1.0), corner(-1.0, 1.0, 1.0), corner(-1.0, 1.0, -1.0)], [-right.x as f32, 0.0, -right.z as f32]),
        // Top
        ([corner(-1.0, 1.0, 1.0), corner(1.0, 1.0, 1.0), corner(1.0, 1.0, -1.0), corner(-1.0, 1.0, -1.0)], [0.0, 1.0, 0.0]),
    ];

    for (pts, n) in faces {
        mesh.push_quad(
            Vertex { pos: pts[0], normal: n, uv: [0.0, 0.0] },
            Vertex { pos: pts[1], normal: n, uv: [1.0, 0.0] },
            Vertex { pos: pts[2], normal: n, uv: [1.0, 1.0] },
            Vertex { pos: pts[3], normal: n, uv: [0.0, 1.0] },
        );
    }
}

/// Metros de aleta que se dibujan a cada lado de un estribo, como mucho.
const ABUTMENT_WING_M: f64 = 9.0;

/// Desnivel mínimo (m) entre el firme y el suelo para que el estribo o su aleta se dibujen: por
/// debajo de esto el puente entra a la cota de la orilla y no hay nada que cerrar.
const ABUTMENT_MIN_HEIGHT_M: f64 = 0.30;

/// Tramos en que se parte la cara del estribo de un borde del firme al otro.
const ABUTMENT_FACE_STEPS: usize = 4;

/// Suelo que deja la escena bajo un estribo: el terreno hundido por el cauce, y nunca más alto que
/// el despeje que el puente guarda bajo el tablero (el MDT de 5 m suele traer el terraplén encima
/// del cauce que el tablero cruza).
fn abutment_bed(x: f64, z: f64, deck_y: f64, terrain: &dyn TerrainSampler, water: Option<&WaterPlan>) -> f64 {
    scene_ground_at(x, z, terrain, water)
        .min(deck_y - crate::surface::output::UNDER_DECK_CLEARANCE_M)
        - 0.15
}

/// Una cara vertical que une una fila de estaciones, del pie de cada una a su coronación.
///
/// Cada estación es `[x, y del pie, z, y de la coronación]`, y lleva su normal en `normals`. Un
/// tramo cuyo pie alcanza la coronación en los dos extremos no es un muro: no se dibuja.
fn push_wall_run(mesh: &mut MeshData, stations: &[[f64; 4]], normals: &[[f32; 3]], tile: f64) {
    let mut previous: Option<[f64; 4]> = None;
    let mut along = 0.0_f64;
    let mut along_previous = 0.0_f64;
    for (k, &here) in stations.iter().enumerate() {
        let normal = normals.get(k).copied().unwrap_or([0.0, 1.0, 0.0]);
        if let Some(prev) = previous {
            along += ((here[0] - prev[0]).squared() + (here[2] - prev[2]).squared()).sqrt();
            let (u0, u1) = ((along_previous / tile) as f32, (along / tile) as f32);
            let v = |y: f64| (y / tile) as f32;
            if here[3] - here[1] >= 0.02 || prev[3] - prev[1] >= 0.02 {
                mesh.push_quad(
                    Vertex { pos: [prev[0] as f32, prev[1] as f32, prev[2] as f32], normal, uv: [u0, v(prev[1])] },
                    Vertex { pos: [here[0] as f32, here[1] as f32, here[2] as f32], normal, uv: [u1, v(here[1])] },
                    Vertex { pos: [here[0] as f32, here[3] as f32, here[2] as f32], normal, uv: [u1, v(here[3])] },
                    Vertex { pos: [prev[0] as f32, prev[3] as f32, prev[2] as f32], normal, uv: [u0, v(prev[3])] },
                );
            }
            along_previous = along;
        }
        previous = Some(here);
    }
}

/// Estribo de un vano: la cara que cierra el terraplén bajo el extremo del tablero, de un borde del
/// firme al otro, y las dos aletas que retienen el relleno por los lados de la calzada.
///
/// La cara baja hasta el suelo que deja la escena bajo el puente (el cauce excavado), así que no
/// queda hueco entre el borde del tablero y el fondo. Las aletas siguen la arista del firme hacia el
/// terraplén mientras el suelo esté por debajo: son las que cierran la esquina entre el estribo y el
/// talud del relleno. Todo es vertical y de una cara, que es lo que ve quien pasa por debajo.
///
/// `dir` es el sentido que sale del vano por este extremo: `-1` hacia los índices menores del
/// corredor y `+1` hacia los mayores, que es también el sentido en que queda el terraplén.
#[allow(clippy::too_many_arguments)]
fn push_bridge_abutment(
    mesh: &mut MeshData,
    end: &Sample3D,
    end_index: usize,
    dir: f64,
    top: f64,
    samples: &[Sample3D],
    seg_is_bridge: &[bool],
    terrain: &dyn TerrainSampler,
    water: Option<&WaterPlan>,
) {
    let tile = f64::from(mesh.mesh_material.uv_tile_m());
    let half = 0.5 * f64::from(end.width_m) + 0.05;
    // La cara del estribo: el plano del extremo del tablero, del suelo al firme. Un tramo que llega
    // al firme en los dos extremos no se dibuja, así que un puente que entra a la cota de la orilla
    // no deja cara.
    let normal = [
        (end.tangent_xz.x * dir) as f32,
        0.0,
        (end.tangent_xz.z * dir) as f32,
    ];
    let stations: Vec<[f64; 4]> = (0..=ABUTMENT_FACE_STEPS)
        .map(|k| {
            let lat = -half + 2.0 * half * (k as f64 / ABUTMENT_FACE_STEPS as f64);
            let p = surface_point(end, lat);
            let bed = abutment_bed(p.x, p.z, end.pos.y, terrain, water);
            [p.x, bed, p.z, top]
        })
        .collect();
    let normals = vec![normal; stations.len()];
    push_wall_run(mesh, &stations, &normals, tile);
    // Las aletas: la arista del firme metida en el terraplén mientras haya relleno que retener. La
    // esquina del estribo es la primera estación de cada una, así que la cara y el muro se tocan.
    let mut runs: [Vec<[f64; 4]>; 2] = [Vec::new(), Vec::new()];
    let mut normals: [Vec<[f32; 3]>; 2] = [Vec::new(), Vec::new()];
    for (slot, side) in [-1.0_f64, 1.0].into_iter().enumerate() {
        let perp = end.tangent_xz.perp();
        let corner = surface_point(end, side * half);
        let bed = abutment_bed(corner.x, corner.z, end.pos.y, terrain, water);
        runs[slot].push([corner.x, bed, corner.z, top]);
        normals[slot].push([(perp.x * side) as f32, 0.0, (perp.z * side) as f32]);
    }
    let mut index = end_index as isize + dir as isize;
    let mut travelled = 0.0_f64;
    let mut previous_pos = end.pos;
    while index >= 0 && (index as usize) < samples.len() {
        // The segment that leaves the deck on this side is the one before a sample reached
        // walking towards the higher indices, and the one at the sample walking the other way.
        let segment = if dir > 0.0 {
            index as usize - 1
        } else {
            index as usize
        };
        if segment >= seg_is_bridge.len() || seg_is_bridge[segment] {
            break;
        }
        let s = &samples[index as usize];
        travelled += s.pos.xz().dist(previous_pos.xz());
        previous_pos = s.pos;
        if travelled > ABUTMENT_WING_M {
            break;
        }
        let edge = s.pos.y - 0.04;
        let perp = s.tangent_xz.perp();
        let mut standing = false;
        let mut stations = [[0.0_f64; 4]; 2];
        for (slot, side) in [-1.0_f64, 1.0].into_iter().enumerate() {
            let p = surface_point(s, side * (0.5 * f64::from(s.width_m) + 0.05));
            // El relleno que retiene la aleta es el que hay: el suelo tal como lo deja la escena.
            standing |= edge - scene_ground_at(p.x, p.z, terrain, water) >= ABUTMENT_MIN_HEIGHT_M;
            let bed = abutment_bed(p.x, p.z, s.pos.y, terrain, water);
            stations[slot] = [p.x, bed, p.z, edge];
            normals[slot].push([(perp.x * side) as f32, 0.0, (perp.z * side) as f32]);
        }
        // El relleno se acaba donde el suelo llega al firme: ahí termina la aleta.
        if !standing {
            break;
        }
        for (slot, station) in stations.into_iter().enumerate() {
            runs[slot].push(station);
        }
        index += dir as isize;
    }
    for slot in 0..2 {
        push_wall_run(mesh, &runs[slot], &normals[slot], tile);
    }
}

struct SurfaceRoadSegment {
    a: Point3,
    b: Point3,
    half_width: f64,
    edge_idx: usize,
    /// Peralte de la sección: el terreno se estampa bajo el firme inclinado, no bajo el eje.
    bank_rad: f64,
    oneway: bool,
    /// Calle urbana: sin cuneta ni talud, el terreno se cose con la acera.
    urban: bool,
    /// Jerarquía de la vía: al coser dos calzadas solapadas manda la de más categoría.
    class: u8,
    /// Who gives way at a junction: finer than `class`, a secondary yields to a primary.
    priority: u8,
    /// Pertenece a la ruta principal (`route_samples`) en modo corredor.
    is_main: bool,
    /// Calzada asfaltada (para no recortar marcas ni interrumpir bordes por un camino de tierra).
    is_asphalt: bool,
    /// Unit direction of `a`→`b`, worked out once when the segment is built.
    ///
    /// Every query that asks for a lateral offset needs it, and normalising it again per candidate
    /// was two square roots per visit. The value is the same one
    /// `(b.xz() - a.xz()).normalized()` gives for the segment's own points.
    dir: Point2,
}

/// Priority of a road at a junction: the lower one gives way and gets the stop line.
pub(crate) fn give_way_rank(kind: HighwayKind) -> u8 {
    match kind {
        HighwayKind::Motorway => 7,
        HighwayKind::Primary => 6,
        HighwayKind::Secondary => 5,
        HighwayKind::Tertiary => 4,
        HighwayKind::Unclassified => 3,
        HighwayKind::Residential => 2,
        HighwayKind::Raceway | HighwayKind::Track => 1,
        HighwayKind::Footway => 0,
    }
}

fn road_class(kind: HighwayKind) -> u8 {
    match kind {
        HighwayKind::Motorway => 4,
        HighwayKind::Primary | HighwayKind::Secondary | HighwayKind::Tertiary => 3,
        HighwayKind::Residential | HighwayKind::Unclassified => 2,
        HighwayKind::Raceway | HighwayKind::Track => 1,
        HighwayKind::Footway => 0,
    }
}

enum GridStorage {
    Empty,
    Dense {
        min_cx: i32,
        min_cz: i32,
        cols: usize,
        rows: usize,
        cells: Vec<Vec<u32>>,
    },
    Sparse(HashMap<(i32, i32), Vec<u32>>),
}

struct RoadSpatialGrid<'a> {
    segments: &'a [SurfaceRoadSegment],
    cell_size: f64,
    storage: GridStorage,
}

impl<'a> RoadSpatialGrid<'a> {
    fn new(segments: &'a [SurfaceRoadSegment], cell_size: f64, pad_radius: f64) -> Self {
        let cell_size = cell_size.max(4.0);
        if segments.is_empty() {
            return Self {
                segments,
                cell_size,
                storage: GridStorage::Empty,
            };
        }

        let mut min_cx = i32::MAX;
        let mut max_cx = i32::MIN;
        let mut min_cz = i32::MAX;
        let mut max_cz = i32::MIN;

        for seg in segments {
            let r = seg.half_width + pad_radius;
            let x0 = ((seg.a.x.min(seg.b.x) - r) / cell_size).floor() as i32;
            let x1 = ((seg.a.x.max(seg.b.x) + r) / cell_size).floor() as i32;
            let z0 = ((seg.a.z.min(seg.b.z) - r) / cell_size).floor() as i32;
            let z1 = ((seg.a.z.max(seg.b.z) + r) / cell_size).floor() as i32;
            min_cx = min_cx.min(x0);
            max_cx = max_cx.max(x1);
            min_cz = min_cz.min(z0);
            max_cz = max_cz.max(z1);
        }

        let cols = (max_cx - min_cx + 1).max(1) as usize;
        let rows = (max_cz - min_cz + 1).max(1) as usize;
        let use_dense = cols.saturating_mul(rows) <= 262_144;

        let storage = if use_dense {
            let mut cells = vec![Vec::new(); cols * rows];
            for (idx, seg) in segments.iter().enumerate() {
                let r = seg.half_width + pad_radius;
                let x0 = ((seg.a.x.min(seg.b.x) - r) / cell_size).floor() as i32;
                let x1 = ((seg.a.x.max(seg.b.x) + r) / cell_size).floor() as i32;
                let z0 = ((seg.a.z.min(seg.b.z) - r) / cell_size).floor() as i32;
                let z1 = ((seg.a.z.max(seg.b.z) + r) / cell_size).floor() as i32;
                let seg_id = idx as u32;
                for cz in z0..=z1 {
                    let row_off = (cz - min_cz) as usize * cols;
                    for cx in x0..=x1 {
                        cells[row_off + (cx - min_cx) as usize].push(seg_id);
                    }
                }
            }
            GridStorage::Dense {
                min_cx,
                min_cz,
                cols,
                rows,
                cells,
            }
        } else {
            let mut map: HashMap<(i32, i32), Vec<u32>> = HashMap::new();
            for (idx, seg) in segments.iter().enumerate() {
                let r = seg.half_width + pad_radius;
                let x0 = ((seg.a.x.min(seg.b.x) - r) / cell_size).floor() as i32;
                let x1 = ((seg.a.x.max(seg.b.x) + r) / cell_size).floor() as i32;
                let z0 = ((seg.a.z.min(seg.b.z) - r) / cell_size).floor() as i32;
                let z1 = ((seg.a.z.max(seg.b.z) + r) / cell_size).floor() as i32;
                let seg_id = idx as u32;
                for cz in z0..=z1 {
                    for cx in x0..=x1 {
                        map.entry((cx, cz)).or_default().push(seg_id);
                    }
                }
            }
            GridStorage::Sparse(map)
        };

        Self {
            segments,
            cell_size,
            storage,
        }
    }

    #[inline]
    fn candidates_at(&self, x: f64, z: f64) -> &[u32] {
        let cx = (x / self.cell_size).floor() as i32;
        let cz = (z / self.cell_size).floor() as i32;
        match &self.storage {
            GridStorage::Empty => &[],
            GridStorage::Dense {
                min_cx,
                min_cz,
                cols,
                rows,
                cells,
            } => {
                let dx = cx - *min_cx;
                let dz = cz - *min_cz;
                if dx < 0 || dz < 0 || dx as usize >= *cols || dz as usize >= *rows {
                    &[]
                } else {
                    &cells[dz as usize * *cols + dx as usize]
                }
            }
            GridStorage::Sparse(map) => map.get(&(cx, cz)).map_or(&[], Vec::as_slice),
        }
    }
}

fn collect_surface_road_segments(
    graph: &RoadGraph,
    elevations: &ElevationSolution,
    route_samples: &[Sample3D],
    active_edges: Option<&HashSet<usize>>,
    is_corridor_mode: bool,
    main_edges: &HashSet<usize>,
) -> Vec<SurfaceRoadSegment> {
    let mut segs = Vec::new();
    let junctions = route_turn_junctions(graph, main_edges);
    for edge in &graph.edges {
        // Los puentes no estampan terreno: el tablero va sobre el cauce y el terreno de debajo
        // tiene que seguir siendo el cauce. Los túneles sí, porque el terreno se abre para que
        // la calzada no quede enterrada.
        if !edge.kind.is_drivable() || edge.bridge || edge.layer > 0 {
            continue;
        }
        if active_edges.is_some_and(|act| !act.contains(&edge.idx)) {
            continue;
        }
        // En modo corredor la calzada que se dibuja es `route_samples`, con su rasante
        // suavizada. Si también entrara la arista cruda, la rejilla tendría dos superficies a
        // distinta cota en el mismo sitio y el cosido copiaría la que no se ve.
        if is_corridor_mode && main_edges.contains(&edge.idx) {
            continue;
        }
        let Some(pts) = elevations.edge_points.get(edge.idx) else {
            continue;
        };
        let hw = edge.width_m as f64 * 0.5;
        let banks: Vec<f64> = edge_point_banks(pts, edge.kind)
            .iter()
            .enumerate()
            .map(|(i, &bank)| bank_flattened(pts[i].xz(), bank, &junctions))
            .collect();
        for (i, w) in pts.windows(2).enumerate() {
            let (a, b) = (w[0], w[1]);
            segs.push(SurfaceRoadSegment {
                a,
                b,
                half_width: hw,
                edge_idx: edge.idx,
                bank_rad: 0.5 * (banks[i] + banks[i + 1]),
                oneway: edge.oneway,
                urban: edge.kind.is_urban(),
                class: road_class(edge.kind),
                priority: give_way_rank(edge.kind),
                is_main: false,
                is_asphalt: edge.surface == RoadSurfaceType::Asphalt,
                dir: b.xz().sub(a.xz()).normalized(),
            });
        }
    }
    // En FreeRoam las calzadas se dibujan por aristas; las muestras del recorrido solo mandan
    // en modo corredor.
    if !is_corridor_mode {
        return segs;
    }
    for w in route_samples.windows(2) {
        if w[0].is_bridge {
            continue;
        }
        let (a, b) = (w[0].pos, w[1].pos);
        segs.push(SurfaceRoadSegment {
            a,
            b,
            half_width: w[0].width_m.max(w[1].width_m) as f64 * 0.5,
            edge_idx: w[0].edge_idx,
            bank_rad: 0.5 * (w[0].bank_rad + w[1].bank_rad),
            oneway: w[0].oneway,
            urban: w[0].kind.is_urban(),
            class: road_class(w[0].kind),
            priority: give_way_rank(w[0].kind),
            is_main: true,
            is_asphalt: w[0].surface == RoadSurfaceType::Asphalt,
            dir: b.xz().sub(a.xz()).normalized(),
        });
    }
    segs
}

/// Collects upper bridge segments so terrain clamping never lets hills poke above a bridge deck
/// while leaving lower roads and deep river beds untouched.
fn collect_bridge_segments(
    graph: &RoadGraph,
    elevations: &ElevationSolution,
    route_samples: &[Sample3D],
    active_edges: Option<&HashSet<usize>>,
    is_corridor_mode: bool,
    main_edges: &HashSet<usize>,
) -> Vec<SurfaceRoadSegment> {
    let mut segs = Vec::new();
    for edge in &graph.edges {
        if !edge.kind.is_drivable() || !(edge.bridge || edge.layer > 0) || edge.tunnel || edge.layer < 0 {
            continue;
        }
        if active_edges.is_some_and(|act| !act.contains(&edge.idx)) {
            continue;
        }
        if is_corridor_mode && main_edges.contains(&edge.idx) {
            continue;
        }
        let Some(pts) = elevations.edge_points.get(edge.idx) else {
            continue;
        };
        let hw = edge.width_m as f64 * 0.5;
        let banks = edge_point_banks(pts, edge.kind);
        for (i, w) in pts.windows(2).enumerate() {
            let (a, b) = (w[0], w[1]);
            segs.push(SurfaceRoadSegment {
                a,
                b,
                half_width: hw,
                edge_idx: edge.idx,
                bank_rad: 0.5 * (banks[i] + banks[i + 1]),
                oneway: edge.oneway,
                urban: edge.kind.is_urban(),
                class: road_class(edge.kind),
                priority: give_way_rank(edge.kind),
                is_main: false,
                is_asphalt: edge.surface == RoadSurfaceType::Asphalt,
                dir: b.xz().sub(a.xz()).normalized(),
            });
        }
    }
    if !is_corridor_mode {
        return segs;
    }
    for w in route_samples.windows(2) {
        if !w[0].is_bridge || w[0].is_tunnel {
            continue;
        }
        let (a, b) = (w[0].pos, w[1].pos);
        segs.push(SurfaceRoadSegment {
            a,
            b,
            half_width: w[0].width_m.max(w[1].width_m) as f64 * 0.5,
            edge_idx: w[0].edge_idx,
            bank_rad: 0.5 * (w[0].bank_rad + w[1].bank_rad),
            oneway: w[0].oneway,
            urban: w[0].kind.is_urban(),
            class: road_class(w[0].kind),
            priority: give_way_rank(w[0].kind),
            is_main: true,
            is_asphalt: w[0].surface == RoadSurfaceType::Asphalt,
            dir: b.xz().sub(a.xz()).normalized(),
        });
    }
    segs
}

/// Peralte de cada punto de la polilínea de una vía, con la misma tabla y el mismo límite de
/// transición que usan las mallas del firme.
fn edge_point_banks(pts: &[Point3], kind: HighwayKind) -> Vec<f64> {
    let n = pts.len();
    let mut distances = vec![0.0; n];
    for i in 1..n {
        distances[i] = distances[i - 1] + pts[i - 1].xz().dist(pts[i].xz());
    }
    let raw: Vec<f64> = (0..n)
        .map(|i| {
            if i == 0 || i + 1 == n {
                return 0.0;
            }
            let v1 = pts[i].xz().sub(pts[i - 1].xz());
            let v2 = pts[i + 1].xz().sub(pts[i].xz());
            let l1 = v1.norm();
            let l2 = v2.norm();
            if l1 < 1e-4 || l2 < 1e-4 {
                return 0.0;
            }
            let curv = v1.cross(v2).atan2(v1.dot(v2)) / (0.5 * (l1 + l2));
            peralte_rad(curv, kind)
        })
        .collect();
    smooth_peralte(&raw, &distances, MAX_PERALTE_GRAD_RAD_PER_M)
}

/// Radio (m) alrededor de un cruce dentro del cual la calzada va sin peralte.
const JUNCTION_FLAT_RADIUS_M: f64 = 14.0;

/// Ángulo mínimo (grados) que tiene que girar la ruta en un nodo para que allí se quite el
/// peralte: un giro cerrado no puede llevar el peralte de la recta al cruce. En un quiebro suave
/// la carretera conserva su peralte, que es lo que hace la real.
const JUNCTION_TURN_DEG: f64 = 80.0;

/// Centros de los nodos en los que la ruta gira de verdad.
///
/// Es la carretera que cambia de dirección la que no puede conservar el peralte: en un cruce se
/// encuentra a la misma cota la vía que sigue de largo.
fn route_turn_junctions(graph: &RoadGraph, main_edges: &HashSet<usize>) -> Vec<Point2> {
    let mut out = Vec::new();
    let outgoing = |edge: &RoadEdge, forward: bool| -> Point2 {
        let n = edge.points.len();
        if n < 2 {
            return Point2::new(1.0, 0.0);
        }
        if forward {
            edge.points[1].sub(edge.points[0]).normalized()
        } else {
            edge.points[n - 2].sub(edge.points[n - 1]).normalized()
        }
    };
    let mut nodes: Vec<u64> = graph
        .adjacency
        .keys()
        .copied()
        .filter(|nid| {
            graph
                .adjacency
                .get(nid)
                .is_some_and(|adj| adj.iter().filter(|er| main_edges.contains(&er.edge_idx)).count() >= 2)
        })
        .collect();
    nodes.sort_unstable();
    let cos_limit = JUNCTION_TURN_DEG.to_radians().cos();
    for nid in nodes {
        let Some(adj) = graph.adjacency.get(&nid) else {
            continue;
        };
        let legs: Vec<&EdgeRef> = adj
            .iter()
            .filter(|er| main_edges.contains(&er.edge_idx))
            .collect();
        let mut turns = false;
        'pairs: for i in 0..legs.len() {
            for j in (i + 1)..legs.len() {
                let a = &graph.edges[legs[i].edge_idx];
                let b = &graph.edges[legs[j].edge_idx];
                let out_a = outgoing(a, legs[i].forward);
                let out_b = outgoing(b, legs[j].forward);
                if -out_a.dot(out_b) < cos_limit {
                    turns = true;
                    break 'pairs;
                }
            }
        }
        if turns {
            if let Some(node) = graph.nodes.get(&nid) {
                out.push(node.pos);
            }
        }
    }
    out
}

/// Peralte de una sección teniendo en cuenta los cruces: en el cruce no hay peralte, solo
/// bombeo. Con el 8 % de un giro cerrado el borde subía 20 cm y la vía que llega se encontraba
/// una losa a distinta altura.
fn bank_flattened(p: Point2, bank: f64, junctions: &[Point2]) -> f64 {
    if bank == 0.0 || junctions.is_empty() {
        return bank;
    }
    let nearest = junctions
        .iter()
        .map(|q| p.dist(*q))
        .fold(f64::INFINITY, f64::min);
    if nearest >= JUNCTION_FLAT_RADIUS_M {
        return bank;
    }
    let t = nearest / JUNCTION_FLAT_RADIUS_M;
    bank * (t * t * (3.0 - 2.0 * t))
}

fn flatten_banks_near_junctions(samples: &mut [Sample3D], junctions: &[Point2]) {
    for sample in samples.iter_mut() {
        sample.bank_rad = bank_flattened(sample.pos.xz(), sample.bank_rad, junctions);
    }
}

fn tile_near_road(
    x0: f64,
    z0: f64,
    x1: f64,
    z1: f64,
    radius: f64,
    grid: &RoadSpatialGrid<'_>,
) -> bool {
    let cs = grid.cell_size;
    let cx0 = ((x0 - radius) / cs).floor() as i32;
    let cx1 = ((x1 + radius) / cs).floor() as i32;
    let cz0 = ((z0 - radius) / cs).floor() as i32;
    let cz1 = ((z1 + radius) / cs).floor() as i32;
    let r2 = radius * radius;
    for cz in cz0..=cz1 {
        for cx in cx0..=cx1 {
            let x_probe = (cx as f64 + 0.5) * cs;
            let z_probe = (cz as f64 + 0.5) * cs;
            for &seg_idx in grid.candidates_at(x_probe, z_probe) {
                let seg = &grid.segments[seg_idx as usize];
                // Distancia del segmento a la baldosa, no de tres puntos suyos: un tramo largo
                // puede cruzar la baldosa con sus extremos y su punto medio lejos de ella.
                if segment_box_distance(seg.a.xz(), seg.b.xz(), [x0, z0, x1, z1]) <= r2 {
                    return true;
                }
            }
        }
    }
    false
}

/// Distancia al cuadrado de un segmento a una caja alineada, cero si la cruza.
///
/// Basta con mirar los dos extremos contra la caja y las cuatro esquinas contra el segmento: la
/// caja es convexa, así que el par más cercano es uno de esos seis.
pub(crate) fn segment_box_distance(a: Point2, b: Point2, rect: [f64; 4]) -> f64 {
    let [x0, z0, x1, z1] = rect;
    let to_box = |p: Point2| {
        let dx = (x0 - p.x).max(0.0).max(p.x - x1);
        let dz = (z0 - p.z).max(0.0).max(p.z - z1);
        dx * dx + dz * dz
    };
    let mut best = to_box(a).min(to_box(b));
    let dir = b - a;
    let len2 = dir.dot(dir);
    for corner in [
        Point2::new(x0, z0),
        Point2::new(x1, z0),
        Point2::new(x0, z1),
        Point2::new(x1, z1),
    ] {
        let t = if len2 > 1e-12 {
            ((corner - a).dot(dir) / len2).clamp(0.0, 1.0)
        } else {
            0.0
        };
        best = best.min(corner.dist_sq(Point2::new(a.x + dir.x * t, a.z + dir.z * t)));
    }
    best
}

/// Paints one longitudinal lane-marking stripe between two consecutive samples, `offset`
/// metres to the right of the centreline and `half_w` metres wide.
/// Altura del firme en un punto `(x, z)` que cae sobre la sección `s`, más el alzado de la
/// pintura: las marcas siguen el bombeo y el peralte en vez de flotar sobre el eje.
fn mark_y(s: &Sample3D, x: f64, z: f64, lift: f64) -> f64 {
    let right = s.tangent_xz.perp();
    let lat = (x - s.pos.x) * right.x + (z - s.pos.z) * right.z;
    s.pos.y + carriageway_offset(s.bank_rad, s.oneway, lat) + lift
}

/// Height of the carriageway under `(x, z)`, `t` of the way along the segment `a`-`b`.
///
/// [`mark_y`] answers with the surface of one sample, which is enough for a stripe of paint a few
/// centimetres wide. A repair patch is two metres long and two wide: on a five per cent grade the
/// far end of it would sink a decimetre into the road and be swallowed by it, and at the edge of
/// the carriageway the raised lip of the asphalt would bury it as well. This one interpolates the
/// centre line, the camber and the edge lip between the two samples, so the decal lies along the
/// surface it is painted on.
fn decal_surface_y(a: &Sample3D, b: &Sample3D, t: f64, right: Point2, x: f64, z: f64) -> f64 {
    let centre_x = a.pos.x + (b.pos.x - a.pos.x) * t;
    let centre_z = a.pos.z + (b.pos.z - a.pos.z) * t;
    let centre_y = a.pos.y + (b.pos.y - a.pos.y) * t;
    let lat = (x - centre_x) * right.x + (z - centre_z) * right.z;
    let bank = a.bank_rad + (b.bank_rad - a.bank_rad) * t;
    let width = f64::from(a.width_m) + (f64::from(b.width_m) - f64::from(a.width_m)) * t;
    let half_width = (width * 0.5).max(1e-6);
    let lip = if lat < 0.0 {
        let lift = a.edge_lift_l + (b.edge_lift_l - a.edge_lift_l) * t;
        lift * ((-lat) / half_width).min(1.0)
    } else {
        let lift = a.edge_lift_r + (b.edge_lift_r - a.edge_lift_r) * t;
        lift * (lat / half_width).min(1.0)
    };
    centre_y + carriageway_offset(bank, a.oneway, lat) + lip
}

/// Altura del firme en `p` sobre las calzadas del cruce, muestreadas igual que al dibujarlas, y
/// si alguna de ellas tapa el punto. El disco de cruce se apoya en esa superficie (con el
/// suavizado del trazado, el bombeo y el peralte); plano, asomaba por el lado cuesta arriba como
/// una mancha oscura.
fn nearest_ribbon_surface(ribbon: &[Vec<Sample3D>], p: Point2) -> Option<(f64, bool)> {
    // Manda la calzada que de verdad tapa el punto (la más alta); si ninguna lo tapa porque el
    // punto cae en el hueco del cruce, vale la más cercana. La altura se interpola entre las dos
    // muestras del tramo, con su bombeo y su peralte, igual que hace la calzada al dibujarse.
    let mut covered: Option<f64> = None;
    let mut nearest: Option<(f64, f64)> = None;
    for samples in ribbon {
        let mut best: Option<(f64, f64, f64, f64, bool)> = None;
        for w in samples.windows(2) {
            let a = &w[0];
            let b = &w[1];
            let ab = b.pos.xz().sub(a.pos.xz());
            let len_sq = ab.dot(ab);
            if len_sq <= 1e-12 {
                continue;
            }
            let t = (p.sub(a.pos.xz()).dot(ab) / len_sq).clamp(0.0, 1.0);
            let proj = a.pos.xz().lerp(b.pos.xz(), t);
            let d2 = p.dist_sq(proj);
            if best.is_some_and(|(best_d2, _, _, _, _)| d2 >= best_d2) {
                continue;
            }
            let tangent = ab.normalized();
            let lat = p.sub(proj).dot(tangent.perp());
            let bank = a.bank_rad + (b.bank_rad - a.bank_rad) * t;
            let width = a.width_m as f64 + (b.width_m as f64 - a.width_m as f64) * t;
            let hw = (width * 0.5).max(1e-6);
            let lift = if lat < 0.0 {
                let l = a.edge_lift_l + (b.edge_lift_l - a.edge_lift_l) * t;
                l * ((-lat) / hw).min(1.0)
            } else {
                let r = a.edge_lift_r + (b.edge_lift_r - a.edge_lift_r) * t;
                r * (lat / hw).min(1.0)
            };
            let y = a.pos.y + (b.pos.y - a.pos.y) * t
                + carriageway_offset(bank, a.oneway, lat)
                + lift;
            let alongside = t > 1e-6 && t < 1.0 - 1e-6;
            best = Some((d2, lat, y, width, alongside));
        }
        let Some((d2, lat, y, width, alongside)) = best else {
            continue;
        };
        if alongside && lat.abs() <= width * 0.5 {
            // La más baja de las calzadas que tapan el punto: el disco nunca puede quedar por
            // encima de ninguna de ellas (era el escalón que hacía botar en los cruces).
            covered = Some(covered.map_or(y, |current: f64| current.min(y)));
        }
        if nearest.is_none_or(|(best_d2, _)| d2 < best_d2) {
            nearest = Some((d2, y));
        }
    }
    covered
        .map(|y| (y, true))
        .or_else(|| nearest.map(|(_, y)| (y, false)))
}

/// World-space repeat length in metres along `u` for the procedural road-paint texture.
const MARKING_UV_TILE_M: f64 = 8.0;
/// `v` slice in `markings.png` for standard/edge paint (soft feathered edges + fine paint grain).
pub(crate) const MARKING_FRESH_V0: f32 = 0.01;
pub(crate) const MARKING_FRESH_V1: f32 = 0.49;
/// `v` slice in `markings.png` for wheel-track worn paint (tire abrasion + asphalt showing through).
const MARKING_WORN_V0: f32 = 0.51;
const MARKING_WORN_V1: f32 = 0.99;

#[inline]
const fn marking_v_band(worn: bool) -> (f32, f32) {
    if worn {
        (MARKING_WORN_V0, MARKING_WORN_V1)
    } else {
        (MARKING_FRESH_V0, MARKING_FRESH_V1)
    }
}

/// Wear level above which a marking samples the worn band of the paint atlas instead of the fresh
/// one. A moderately worn line keeps the worn texture without losing any of its geometry.
const WEAR_TEXTURE_THRESHOLD: f32 = 0.35;
/// Wear level above which dashes start being dropped; at `wear == 1.0` the drop fraction reaches
/// [`WORN_DASH_DROP_AT_FULL`]. Below it, a line keeps every dash at full length.
const WEAR_DASH_DROP_ONSET: f32 = 0.60;
/// Fraction of a dashed line's dashes dropped at full wear.
const WORN_DASH_DROP_AT_FULL: f32 = 0.70;
/// Fraction of the `on` length that survives at full wear (a fully worn dash is a short stub).
const WORN_DASH_MIN_ON_FRACTION: f32 = 0.30;

/// Texture band for a marking at a given wear level (`0.0` crisp, `1.0` almost gone).
#[inline]
const fn marking_wear_band(wear: f32) -> (f32, f32) {
    marking_v_band(wear >= WEAR_TEXTURE_THRESHOLD)
}

#[allow(clippy::too_many_arguments)]
fn push_lane_mark(
    mesh: &mut MeshData,
    a: &Sample3D,
    b: &Sample3D,
    ra: Point2,
    rb: Point2,
    an: [f32; 3],
    bn: [f32; 3],
    offset: f64,
    half_w: f64,
    ua: f32,
    ub: f32,
    wear: f32,
) {
    const LIFT: f64 = 0.015;
    let (v0, v1) = marking_wear_band(wear);
    let corner = |s: &Sample3D, r: Point2, n: [f32; 3], lat: f64| -> [f32; 3] {
        let x = s.pos.x + r.x * lat;
        let z = s.pos.z + r.z * lat;
        [
            (x + n[0] as f64 * LIFT) as f32,
            mark_y(s, x, z, LIFT) as f32,
            (z + n[2] as f64 * LIFT) as f32,
        ]
    };
    mesh.push_quad(
        Vertex {
            pos: corner(a, ra, an, offset - half_w),
            normal: an,
            uv: [ua, v0],
        },
        Vertex {
            pos: corner(a, ra, an, offset + half_w),
            normal: an,
            uv: [ua, v1],
        },
        Vertex {
            pos: corner(b, rb, bn, offset + half_w),
            normal: bn,
            uv: [ub, v1],
        },
        Vertex {
            pos: corner(b, rb, bn, offset - half_w),
            normal: bn,
            uv: [ub, v0],
        },
    );
}

/// Half the width of one tyre track, in metres. A car's wheel path is about 0.6 m wide, so two
/// tracks per lane leave a clean strip between them and under the mirror.
pub const TYRE_TRACK_HALF_W_M: f64 = 0.30;
/// Distance from the centre of a lane to the centre of one of its two tyre tracks.
///
/// Real traffic rides about 0.55 m either side of the lane centre, which is what puts the tracks
/// under the wheels of a car that keeps to the middle of its lane.
pub const TYRE_TRACK_OFFSET_M: f64 = 0.55;

/// Paints the two tyre tracks of one lane along a segment of carriageway.
///
/// The band is a quad with the wear texture stretched across it, laid `MARKING_LIFT_M` above the
/// asphalt just like the paint so it never z-fights with the road. It joins the single shared
/// `mat_wear` mesh, so a road with tracks on every lane still costs one draw call.
#[allow(clippy::too_many_arguments)]
fn push_tyre_tracks(
    mesh: &mut MeshData,
    a: &Sample3D,
    b: &Sample3D,
    an: [f32; 3],
    bn: [f32; 3],
    lane_centre: f64,
    ua: f32,
    ub: f32,
) {
    /// Same lift the paint uses, so the gear lies on the asphalt and not inside it.
    const LIFT: f64 = 0.015;
    let ra = a.tangent_xz.perp();
    let rb = b.tangent_xz.perp();
    let corner = |s: &Sample3D, r: Point2, n: [f32; 3], lat: f64| -> [f32; 3] {
        let x = s.pos.x + r.x * lat;
        let z = s.pos.z + r.z * lat;
        [
            (x + f64::from(n[0]) * LIFT) as f32,
            mark_y(s, x, z, LIFT) as f32,
            (z + f64::from(n[2]) * LIFT) as f32,
        ]
    };
    for side in [-TYRE_TRACK_OFFSET_M, TYRE_TRACK_OFFSET_M] {
        let centre = lane_centre + side;
        let (l, r) = (centre - TYRE_TRACK_HALF_W_M, centre + TYRE_TRACK_HALF_W_M);
        // `u` runs along the road (the wear texture's streaks), `v` across the band (its feathered
        // edge), unlike the marking atlas whose `v` selects a band of the sheet.
        mesh.push_quad(
            Vertex { pos: corner(a, ra, an, l), normal: an, uv: [ua, 0.0] },
            Vertex { pos: corner(a, ra, an, r), normal: an, uv: [ua, 1.0] },
            Vertex { pos: corner(b, rb, bn, r), normal: bn, uv: [ub, 1.0] },
            Vertex { pos: corner(b, rb, bn, l), normal: bn, uv: [ub, 0.0] },
        );
    }
}

/// Lift of the decals over the asphalt (m).
///
/// Slightly under [`MARKING_LIFT_M`], so the paint of the lane and the edge lines is drawn over a
/// patch instead of fighting it, and high enough over the carriageway that nothing z-fights.
pub const DECAL_LIFT_M: f64 = 0.008;

/// Seed of the decals of one road: the same way always carries the same repairs.
fn decal_seed(way_id: u64) -> u32 {
    let low = way_id as u32;
    let high = (way_id >> 32) as u32;
    low.wrapping_mul(0x9e37_79b9) ^ high.wrapping_mul(0x85eb_ca6b) ^ 0x51ed_270b
}

/// UV rectangle `[u0, v0, u1, v1]` of a decal-atlas cell, mirrored from the textured side.
fn decal_cell_uv(cell: u32) -> [f32; 4] {
    let columns = decals::DECAL_ATLAS_COLUMNS as f32;
    let rows = decals::DECAL_ATLAS_ROWS as f32;
    let col = (cell % decals::DECAL_ATLAS_COLUMNS) as f32;
    let row = (cell / decals::DECAL_ATLAS_COLUMNS) as f32;
    [
        col / columns,
        row / rows,
        (col + 1.0) / columns,
        (row + 1.0) / rows,
    ]
}

/// Turns one planned [`decals::Decal`] of a segment into quads on `mesh`.
///
/// A decal that repeats along the road is cut at the tile borders of its texture, so a 40 m tar
/// snake never smears one tile across the whole of it: each piece samples the cell from its border
/// to the next one.
#[allow(clippy::too_many_arguments)]
fn push_decal(
    mesh: &mut MeshData,
    a: &Sample3D,
    b: &Sample3D,
    ra: Point2,
    rb: Point2,
    an: [f32; 3],
    bn: [f32; 3],
    decal: &decals::Decal,
) {
    let len = (b.distance_3d - a.distance_3d).max(1e-6);
    let corner = |s: f64, lat: f64| -> [f32; 3] {
        let t = (s / len).clamp(0.0, 1.0);
        let r = ra.lerp(rb, t);
        let x = a.pos.x + (b.pos.x - a.pos.x) * t + r.x * lat;
        let z = a.pos.z + (b.pos.z - a.pos.z) * t + r.z * lat;
        [
            x as f32,
            (decal_surface_y(a, b, t, r, x, z) + DECAL_LIFT_M) as f32,
            z as f32,
        ]
    };
    let [u0, v0, u1, v1] = decal_cell_uv(decal.kind.atlas_cell());
    // Across the road the decal is one piece: its width is a metre or two. Along the road it may
    // repeat, and the atlas cell is sampled once per repeat.
    let repeat = decal.kind.repeat_m();
    if decal.kind.u_across() {
        // A transverse seal: the crack runs across the road, so the cell tiles along `u` across
        // the carriageway and the seal's thickness is one slice of its `v`.
        let tile = repeat.unwrap_or(1.2);
        let (lat_lo, lat_hi) = (
            decal.lateral_start - decal.half_width_m,
            decal.lateral_start + decal.half_width_m,
        );
        let first = (lat_lo / tile + f64::from(decal.u_phase)).floor() as i64;
        let last = (lat_hi / tile + f64::from(decal.u_phase)).floor() as i64;
        // The cell is a snake along `u`; the slice of `v` the seal occupies is the middle band.
        let (sv0, sv1) = (v0, v1);
        for k in first..last {
            let piece_lo = ((k as f64 - f64::from(decal.u_phase)) * tile).max(lat_lo);
            let piece_hi = (((k + 1) as f64 - f64::from(decal.u_phase)) * tile).min(lat_hi);
            if piece_hi - piece_lo < 1e-3 {
                continue;
            }
            let ua = u0 + (piece_lo / tile + f64::from(decal.u_phase) - k as f64) as f32 * (u1 - u0);
            let ub = u0 + (piece_hi / tile + f64::from(decal.u_phase) - k as f64) as f32 * (u1 - u0);
            let s0 = decal.s_start;
            let s1 = decal.s_end;
            mesh.push_quad(
                Vertex { pos: corner(s0, piece_lo), normal: an, uv: [ua, sv0] },
                Vertex { pos: corner(s0, piece_hi), normal: an, uv: [ub, sv0] },
                Vertex { pos: corner(s1, piece_hi), normal: bn, uv: [ub, sv1] },
                Vertex { pos: corner(s1, piece_lo), normal: bn, uv: [ua, sv1] },
            );
        }
        return;
    }
    // Along the road: either the whole cell once (a patch, a cover) or one tile per repeat.
    let pieces: Vec<(f64, f64, f32, f32)> = match repeat {
        Some(tile) => {
            let base = a.distance_3d;
            let f0 = (base + decal.s_start) / tile + f64::from(decal.u_phase);
            let f1 = (base + decal.s_end) / tile + f64::from(decal.u_phase);
            let first = f0.floor() as i64;
            let last = f1.floor() as i64;
            let mut out = Vec::with_capacity((last - first + 1).max(1) as usize);
            for k in first..=last {
                let piece_lo = ((k as f64 - f64::from(decal.u_phase)) * tile - base).max(decal.s_start);
                let piece_hi = (((k + 1) as f64 - f64::from(decal.u_phase)) * tile - base)
                    .min(decal.s_end);
                if piece_hi - piece_lo < 1e-3 {
                    continue;
                }
                let ua = u0
                    + (((piece_lo + base) / tile + f64::from(decal.u_phase)) - k as f64) as f32
                        * (u1 - u0);
                let ub = u0
                    + (((piece_hi + base) / tile + f64::from(decal.u_phase)) - k as f64) as f32
                        * (u1 - u0);
                out.push((piece_lo, piece_hi, ua, ub));
            }
            out
        }
        None => vec![(decal.s_start, decal.s_end, u0, u1)],
    };
    // `v` runs across the decal; the broken edge mirrors it on the left side so its gravel side
    // always falls on the outside of the carriageway.
    let flip = matches!(decal.kind, decals::DecalKind::BrokenEdge) && decal.lateral_start < 0.0;
    let (w0, w1) = if flip { (v1, v0) } else { (v0, v1) };
    for (s0, s1, ua, ub) in pieces {
        let t0 = (s0 / len).clamp(0.0, 1.0);
        let t1 = (s1 / len).clamp(0.0, 1.0);
        let lat0_lo = decal.lateral_start
            + (decal.lateral_end - decal.lateral_start) * t0
            - decal.half_width_m;
        let lat0_hi = lat0_lo + 2.0 * decal.half_width_m;
        let lat1_lo = decal.lateral_start
            + (decal.lateral_end - decal.lateral_start) * t1
            - decal.half_width_m;
        let lat1_hi = lat1_lo + 2.0 * decal.half_width_m;
        mesh.push_quad(
            Vertex { pos: corner(s0, lat0_lo), normal: an, uv: [ua, w0] },
            Vertex { pos: corner(s0, lat0_hi), normal: an, uv: [ua, w1] },
            Vertex { pos: corner(s1, lat1_hi), normal: bn, uv: [ub, w1] },
            Vertex { pos: corner(s1, lat1_lo), normal: bn, uv: [ub, w0] },
        );
    }
}

/// Clase de vía que decide el trazo de las marcas longitudinales (catálogo de marcas viales de la
/// Norma 8.2-IC, BOE 17-06-2025, BOE-A-2025-12199, medidas en metros).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum RoadMarkClass {
    /// Autopistas y autovías.
    Motorway,
    /// Carreteras multicarril y convencionales, travesías.
    Interurban,
    /// Vías urbanas.
    Urban,
}

/// Lo que lleva la línea central de un tramo de calzada de doble sentido.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum CentreKind {
    Dashed,
    Solid,
    Double,
    /// Trazos cortos que avisan de una continua más adelante.
    Preaviso,
    /// Una continua adosada a una discontinua (M-3.x): solo se puede adelantar en el sentido cuya
    /// línea es discontinua. `solid_left` es `true` cuando la continua está a la izquierda del
    /// sentido de la marcha (desplazamiento lateral negativo).
    OvertakingOneSide { solid_left: bool },
}

/// Trazo y hueco de una marca discontinua, en metros, con su ancho.
#[derive(Clone, Copy, Debug, PartialEq)]
struct DashStyle {
    width: f64,
    on: f64,
    off: f64,
}

/// Anchura de línea en vías urbanas, calzadas < 6,0 m o sin arcén: 0,10 m
/// (Norma 8.2-IC, apartado 3.1.1 M-1.3 y apartados 3.2.1/3.2.2 M-2.2/M-2.6).
const LINE_WIDTH_NARROW_OR_URBAN_M: f64 = 0.10;
/// Anchura de línea en carreteras convencionales con calzada >= 6,0 m y arcén, y autovías: 0,15 m
/// (Norma 8.2-IC, apartado 3.1.1 M-1.1/M-1.2 y apartados 3.2.1/3.2.2 M-2.1/M-2.6).
const LINE_WIDTH_INTERURBAN_M: f64 = 0.15;
/// Separación de carriles en autopista/autovía M-1.1: 5,0 m trazo / 12,0 m vano
/// (Norma 8.2-IC, apartado 3.1.1, marca M-1.1).
const M11_ON_M: f64 = 5.0;
const M11_OFF_M: f64 = 12.0;
/// Separación de carriles en carretera convencional M-1.2: 4,0 m trazo / 8,5 m vano
/// (Norma 8.2-IC / catálogo BOE-A-2025-12199, marca M-1.2; en la redacción de 1987, 3,5 / 9,0 m,
/// mismo período de 12,5 m).
const M12_ON_M: f64 = 4.0;
const M12_OFF_M: f64 = 8.5;
/// Separación de carriles en vía urbana M-1.3: 2,0 m trazo / 5,5 m vano
/// (Norma 8.2-IC, apartado 3.1.1, marca M-1.3).
const M13_ON_M: f64 = 2.0;
const M13_OFF_M: f64 = 5.5;
/// Preaviso de continua en convencional M-1.9: 3,5 m trazo / 1,5 m vano
/// (Norma 8.2-IC, apartado 3.1.2, marca M-1.9).
const M19_ON_M: f64 = 3.5;
const M19_OFF_M: f64 = 1.5;
/// Preaviso de continua en vía urbana M-1.10: 2,0 m trazo / 1,0 m vano
/// (Norma 8.2-IC, apartado 3.1.2, marca M-1.10).
const M110_ON_M: f64 = 2.0;
const M110_OFF_M: f64 = 1.0;

/// Distancia máxima a la que se pinta el preaviso (M-1.9/M-1.10) antes de una continua
/// (Norma 8.2-IC, apartado 3.1.2).
const PREAVISO_AHEAD_M: f64 = 50.0;
/// Distancia de la línea central a un cruce a partir de la cual deja de ser continua por
/// aproximación (Norma 8.2-IC, apartado 3.2.1).
const CROSSING_APPROACH_M: f64 = 30.0;
/// Hueco entre las dos líneas de una doble continua (M-2.3, Norma 8.2-IC, apartado 3.2.3).
const DOUBLE_LINE_GAP_M: f64 = 0.10;

fn mark_class(kind: HighwayKind, urban: bool, oneway: bool) -> RoadMarkClass {
    if kind == HighwayKind::Motorway && oneway {
        RoadMarkClass::Motorway
    } else if urban {
        RoadMarkClass::Urban
    } else {
        RoadMarkClass::Interurban
    }
}

/// Anchura de marca longitudinal (eje, carriles o borde): 0,10 m en vía urbana, calzada < 6,0 m o
/// sin arcén; 0,15 m en carreteras convencionales con calzada >= 6,0 m y arcén (Norma 8.2-IC,
/// apartados 3.1.1, 3.2.1 y 3.2.2).
fn line_width_for(class: RoadMarkClass, width_m: f32, has_shoulder: bool) -> f64 {
    if class == RoadMarkClass::Urban || width_m < 6.0 || !has_shoulder {
        LINE_WIDTH_NARROW_OR_URBAN_M
    } else {
        LINE_WIDTH_INTERURBAN_M
    }
}

/// M-1.1 (autovía, 5/12), M-1.2 (convencional, 4/8,5) o M-1.3 (urbana, 2/5,5) según la clase.
fn dashed_style(class: RoadMarkClass, width: f64) -> DashStyle {
    match class {
        RoadMarkClass::Motorway => DashStyle { width, on: M11_ON_M, off: M11_OFF_M },
        RoadMarkClass::Interurban => DashStyle { width, on: M12_ON_M, off: M12_OFF_M },
        RoadMarkClass::Urban => DashStyle { width, on: M13_ON_M, off: M13_OFF_M },
    }
}

/// Preaviso de marca continua: M-1.9 (convencional, 3,5/1,5) o M-1.10 (urbana, 2/1). El catálogo
/// no define el M-1.9 para autovía: se usa el convencional.
fn preaviso_style(class: RoadMarkClass, width: f64) -> DashStyle {
    match class {
        RoadMarkClass::Urban => DashStyle { width, on: M110_ON_M, off: M110_OFF_M },
        RoadMarkClass::Motorway | RoadMarkClass::Interurban => {
            DashStyle { width, on: M19_ON_M, off: M19_OFF_M }
        }
    }
}

/// Hay una línea continua en `solid[j]` a menos de `ahead_m` por delante de `i`, en la misma
/// calzada continua (sigue aunque cambien las etiquetas o el `way_id` en un nodo de dos aristas).
fn solid_within(solid: &[bool], samples: &[Sample3D], i: usize, ahead_m: f64) -> bool {
    let start = samples[i].distance_2d;
    let oneway = samples[i].oneway;
    for j in i + 1..samples.len() {
        if samples[j].distance_2d - start > ahead_m
            || samples[j].surface != RoadSurfaceType::Asphalt
            || samples[j].oneway != oneway
        {
            break;
        }
        if solid[j] {
            return true;
        }
    }
    false
}

/// Las estaciones de la ruta en las que cada sentido tiene prohibido adelantar, medidas sobre el
/// terreno y los edificios del escenario.
struct SightSolid {
    /// Sentido de la marcha (el que va hacia estaciones crecientes).
    forward: Vec<bool>,
    /// Sentido contrario.
    backward: Vec<bool>,
}

impl MeshGenerator {
    /// Mide la distancia de visibilidad de adelantamiento a lo largo del eje resuelto y la traduce
    /// a los tramos en que cada sentido tiene prohibido adelantar.
    ///
    /// La visibilidad se mide hasta la distancia de la tabla 3.3: más allá de ella la norma ya no
    /// distingue, y medir más solo cuesta tiempo.
    fn sight_solid(
        &self,
        samples: &[Sample3D],
        terrain: &dyn TerrainSampler,
        buildings: &[BuildingInput],
    ) -> SightSolid {
        let stations: Vec<SightStation> = samples
            .iter()
            .map(|s| SightStation {
                pos: s.pos,
                tangent: s.tangent_xz,
                half_width: 0.5 * f64::from(s.width_m),
                station: s.distance_2d,
            })
            .collect();
        // Los edificios son lo único que la ruta no puede ver a través: su huella separa dos
        // tramos de carretera igual que un desmonte. Se descartan los que no llegan a la altura
        // de los ojos.
        let mut obstacles = SightObstacles::new(60.0);
        for building in buildings {
            if building.polygon.len() < 3 {
                continue;
            }
            let n = building.polygon.len() as f64;
            let (sx, sz) = building
                .polygon
                .iter()
                .fold((0.0, 0.0), |(ax, az), p| (ax + p.x, az + p.z));
            let ground = terrain.sample_height(sx / n, sz / n);
            obstacles.push(
                building.polygon.clone(),
                ground + f64::from(building.effective_height_m()),
            );
        }
        let profile = SightProfile::compute(
            &stations,
            terrain,
            &obstacles,
            crate::sight::max_measured_sight_m(),
        );
        let mut da1 = Vec::with_capacity(samples.len());
        let mut da2 = Vec::with_capacity(samples.len());
        for s in samples {
            let tags = self.street.road_tags(s.way_id);
            let limits = crate::sight::overtaking_limits(crate::sight::design_speed_kmh(
                s.kind,
                tags.maxspeed_kmh,
            ));
            da1.push(limits.da1);
            da2.push(limits.da2);
        }
        let along: Vec<f64> = stations.iter().map(|s| s.station).collect();
        SightSolid {
            forward: forbidden_stations(&profile.forward, &along, &da1, &da2, true),
            backward: forbidden_stations(&profile.backward, &along, &da1, &da2, false),
        }
    }
}

/// La línea central que pide la visibilidad medida en un tramo: continua cuando ninguno de los dos
/// sentidos ve lo suficiente para adelantar, y adosada a una discontinua cuando solo uno no ve.
///
/// La glorieta no entra: su eje no lleva línea central y la regla de curvatura ya la deja como
/// estaba.
fn sight_centre_kind(
    sight: Option<&SightSolid>,
    i: usize,
    is_roundabout: bool,
) -> Option<CentreKind> {
    if is_roundabout {
        return None;
    }
    let sight = sight?;
    let forward = sight.forward[i] || sight.forward[i + 1];
    let backward = sight.backward[i] || sight.backward[i + 1];
    match (forward, backward) {
        (true, true) => Some(CentreKind::Solid),
        (true, false) => Some(CentreKind::OvertakingOneSide { solid_left: false }),
        (false, true) => Some(CentreKind::OvertakingOneSide { solid_left: true }),
        (false, false) => None,
    }
}

/// Centre kind named by the directional `overtaking:forward`/`overtaking:backward` tags.
///
/// The forward direction keeps to the right of the axis and the oncoming (backward) direction to
/// the left, so `solid_left` is `true` exactly when the backward direction is the one forbidden
/// to overtake. A single direction tag alone does not decide the whole line and returns `None`, so
/// the geometry/class rule keeps its say.
fn overtaking_tags_kind(tags: RoadStreetTags) -> Option<CentreKind> {
    match (tags.overtaking_forward, tags.overtaking_backward) {
        // Both directions forbid overtaking: one continuous line, like `overtaking=no`.
        (Some(false), Some(false)) => Some(CentreKind::Solid),
        (Some(false), Some(true)) => Some(CentreKind::OvertakingOneSide { solid_left: false }),
        (Some(true), Some(false)) => Some(CentreKind::OvertakingOneSide { solid_left: true }),
        // Both allowed (or only one side tagged): let the existing rule decide.
        _ => None,
    }
}

/// Wear level of the centre paint over a route-distance segment, from the photo's per-stretch wear
/// map. When the photo says nothing the narrow-road heuristic applies, so an untagged narrow road
/// keeps its worn look while a photographed stretch takes exactly the wear the photo shows.
fn centre_wear_for(
    seg_start: f64,
    seg_end: f64,
    width_m: f32,
    worn_map: &[(f64, f64, f32)],
) -> f32 {
    let mut best: Option<f32> = None;
    for &(s0, s1, w) in worn_map {
        if seg_start < s1 && seg_end > s0 {
            best = Some(best.map_or(w, |b: f32| b.max(w)));
        }
    }
    best.unwrap_or(if width_m < 6.5 { 0.4 } else { 0.0 })
}

/// Interpolates the `ua`→`ub` longitudinal texture coordinate at `t`.
fn lerp_u(ua: f32, ub: f32, t: f64) -> f32 {
    ua + (ub - ua) * t as f32
}

/// Paints a dashed longitudinal line of the M-1.x pattern along one segment: the dash phase is
/// kept along the road, so a dash can start or end inside the segment.
#[allow(clippy::too_many_arguments)]
fn push_dashed_mark(
    mesh: &mut MeshData,
    a: &Sample3D,
    b: &Sample3D,
    an: [f32; 3],
    bn: [f32; 3],
    offset: f64,
    style: DashStyle,
    ua: f32,
    ub: f32,
    wear: f32,
) {
    let len = b.distance_2d - a.distance_2d;
    if len <= 1e-6 {
        return;
    }
    let period = style.on + style.off;
    let mut k = (a.distance_2d / period).floor();
    loop {
        let start = k * period;
        if start >= b.distance_2d {
            break;
        }
        // Worn paint reads as gaps in the dashed line: past a wear threshold a deterministic
        // fraction of dashes is dropped, and the survivors shrink toward a short stub, so a
        // half-faded stretch is visibly broken instead of a crisp M-1.x.
        if wear >= WEAR_DASH_DROP_ONSET && dash_hash_unit(k as i64) < dash_drop_fraction(wear) {
            k += 1.0;
            continue;
        }
        let on = style.on * f64::from(dash_on_fraction(wear));
        let s0 = start.max(a.distance_2d);
        let s1 = (start + on).min(b.distance_2d);
        if s1 > s0 {
            let t0 = (s0 - a.distance_2d) / len;
            let t1 = (s1 - a.distance_2d) / len;
            let sa = lerp_sample_3d(a, b, t0);
            let sb = lerp_sample_3d(a, b, t1);
            push_lane_mark(
                mesh,
                &sa,
                &sb,
                sa.tangent_xz.perp(),
                sb.tangent_xz.perp(),
                an,
                bn,
                offset,
                style.width * 0.5,
                lerp_u(ua, ub, t0),
                lerp_u(ua, ub, t1),
                wear,
            );
        }
        k += 1.0;
    }
}

/// Deterministic `0..1` hash of a dash index, so the worn-out dashes are stable across runs and
/// never flicker between builds.
fn dash_hash_unit(k: i64) -> f32 {
    let mut x = k as u64;
    x ^= x >> 33;
    x = x.wrapping_mul(0xFF51_AFD7_ED55_8CCD);
    x ^= x >> 33;
    x = x.wrapping_mul(0xC4CE_B9FE_1A85_EC53);
    x ^= x >> 33;
    ((x & 0x00FF_FFFF) as f32) / 16_777_216.0
}

/// Fraction of dashes dropped at a given wear level, `0.0` at [`WEAR_DASH_DROP_ONSET`] and
/// [`WORN_DASH_DROP_AT_FULL`] at full wear.
fn dash_drop_fraction(wear: f32) -> f32 {
    ((wear - WEAR_DASH_DROP_ONSET) / (1.0 - WEAR_DASH_DROP_ONSET)).clamp(0.0, 1.0)
        * WORN_DASH_DROP_AT_FULL
}

/// Fraction of the `on` length that survives at a given wear level: full below the drop onset and
/// shrinking toward [`WORN_DASH_MIN_ON_FRACTION`] at full wear.
fn dash_on_fraction(wear: f32) -> f32 {
    let t = ((wear - WEAR_DASH_DROP_ONSET) / (1.0 - WEAR_DASH_DROP_ONSET)).clamp(0.0, 1.0);
    1.0 - (1.0 - WORN_DASH_MIN_ON_FRACTION) * t
}

/// Paints the centre line of a two-way road along one segment, as `kind` says.
#[allow(clippy::too_many_arguments)]
fn emit_centre_paint(
    mesh: &mut MeshData,
    a: &Sample3D,
    b: &Sample3D,
    an: [f32; 3],
    bn: [f32; 3],
    offset: f64,
    kind: CentreKind,
    class: RoadMarkClass,
    line_width: f64,
    ua: f32,
    ub: f32,
    wear: f32,
) {
    let ra = a.tangent_xz.perp();
    let rb = b.tangent_xz.perp();
    match kind {
        CentreKind::Dashed => {
            push_dashed_mark(mesh, a, b, an, bn, offset, dashed_style(class, line_width), ua, ub, wear);
        }
        CentreKind::Preaviso => {
            push_dashed_mark(mesh, a, b, an, bn, offset, preaviso_style(class, line_width), ua, ub, wear);
        }
        CentreKind::Solid => {
            push_lane_mark(mesh, a, b, ra, rb, an, bn, offset, line_width * 0.5, ua, ub, wear);
        }
        CentreKind::Double => {
            let step = DOUBLE_LINE_GAP_M * 0.5 + line_width * 0.5;
            for side in [-1.0, 1.0] {
                push_lane_mark(
                    mesh,
                    a,
                    b,
                    ra,
                    rb,
                    an,
                    bn,
                    offset + side * step,
                    line_width * 0.5,
                    ua,
                    ub,
                    wear,
                );
            }
        }
        CentreKind::OvertakingOneSide { solid_left } => {
            let step = DOUBLE_LINE_GAP_M * 0.5 + line_width * 0.5;
            for side in [-1.0_f64, 1.0_f64] {
                let off = offset + side * step;
                let is_solid = if side < 0.0 { solid_left } else { !solid_left };
                if is_solid {
                    push_lane_mark(mesh, a, b, ra, rb, an, bn, off, line_width * 0.5, ua, ub, wear);
                } else {
                    push_dashed_mark(
                        mesh,
                        a,
                        b,
                        an,
                        bn,
                        off,
                        dashed_style(class, line_width),
                        ua,
                        ub,
                        wear,
                    );
                }
            }
        }
    }
}

/// Tipo de línea de borde en un segmento: continua (M-2.6) o discontinua de boca de cruce.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum EdgeMarkKind {
    Solid,
    DashedMouth,
}

/// Datos precalculados de las marcas longitudinales de un segmento de calzada.
struct SegMarkFrame {
    seg_idx: usize,
    al: Point3,
    bl: Point3,
    ar: Point3,
    br: Point3,
    an: [f32; 3],
    bn: [f32; 3],
    ua: f32,
    ub: f32,
    lanes: usize,
    oneway: bool,
    class: RoadMarkClass,
    centre_line_w: f64,
    edge_l_w: f64,
    edge_r_w: f64,
    centre_active: bool,
    centre_kind: Option<CentreKind>,
    /// Wear level of the centre paint on this segment (`0.0` crisp, `1.0` almost gone), resolved
    /// from the photo's per-stretch wear map for the main corridor and the width heuristic for
    /// branch edges.
    centre_wear: f32,
    edge_l: Option<EdgeMarkKind>,
    edge_r: Option<EdgeMarkKind>,
    /// How far inside the edge of the asphalt the edge line is painted, in metres: the recess of
    /// the standard plus the paved shoulder the segment carries.
    edge_inset_m: f64,
}

/// Trazo y vano de la línea discontinua de borde en bocas de cruce y glorietas (1,0 m / 1,0 m,
/// Norma 8.2-IC, apartado 3.1.3).
const EDGE_MOUTH_ON_M: f64 = 1.0;
const EDGE_MOUTH_OFF_M: f64 = 1.0;
/// Retranqueo interior de la línea de borde respecto al canto del firme (Norma 8.2-IC, apdo. 3.2.2).
const EDGE_INSET_M: f64 = 0.26;

fn emit_longitudinal_markings(
    samples: &[Sample3D],
    frames: &[SegMarkFrame],
    mesh: &mut MeshData,
) {
    if frames.is_empty() {
        return;
    }
    emit_centre_and_lane_runs(samples, frames, mesh);
    emit_edge_runs(samples, frames, true, mesh);
    emit_edge_runs(samples, frames, false, mesh);
}

fn emit_centre_and_lane_runs(
    samples: &[Sample3D],
    frames: &[SegMarkFrame],
    mesh: &mut MeshData,
) {
    let mut i = 0;
    while i < frames.len() {
        let f = &frames[i];
        if !f.centre_active || f.centre_kind.is_none() {
            i += 1;
            continue;
        }
        // Contiguous island of active centre/lane segments (even if kind shifts Solid <-> Dashed).
        let island_start = i;
        while i + 1 < frames.len()
            && frames[i + 1].seg_idx == frames[i].seg_idx + 1
            && frames[i + 1].centre_active
            && frames[i + 1].centre_kind.is_some()
        {
            i += 1;
        }
        let island_end = i;
        let s0 = samples[frames[island_start].seg_idx].distance_2d;
        let s1 = samples[frames[island_end].seg_idx + 1].distance_2d;
        let island_len = s1 - s0;
        let island_period = {
            let st = dashed_style(frames[island_start].class, frames[island_start].centre_line_w);
            st.on + st.off
        };
        if island_len < island_period {
            i += 1;
            continue;
        }

        // Emit lane separators (when lanes > 2) and centre line across sub-runs.
        let mut j = island_start;
        while j <= island_end {
            let fj = &frames[j];
            let sub_start = j;
            while j < island_end
                && frames[j + 1].centre_kind == fj.centre_kind
                && frames[j + 1].class == fj.class
                && frames[j + 1].lanes == fj.lanes
                && frames[j + 1].oneway == fj.oneway
                && (frames[j + 1].centre_line_w - fj.centre_line_w).abs() < 1e-4
            {
                j += 1;
            }
            let sub_end = j;
            let sub_len = samples[frames[sub_end].seg_idx + 1].distance_2d
                - samples[frames[sub_start].seg_idx].distance_2d;
            let kind = fj.centre_kind.unwrap();
            let class = fj.class;
            let line_w = fj.centre_line_w;
            let min_sub_len = match kind {
                CentreKind::Dashed => {
                    let st = dashed_style(class, line_w);
                    st.on + st.off
                }
                CentreKind::Preaviso => {
                    let st = preaviso_style(class, line_w);
                    st.on + st.off
                }
                CentreKind::Solid | CentreKind::Double => 0.0,
                // The dashed half needs a full period to read as dashed; the solid half would
                // stand alone without it.
                CentreKind::OvertakingOneSide { .. } => {
                    let st = dashed_style(class, line_w);
                    st.on + st.off
                }
            };
            let lanes = fj.lanes;
            let centre_index = (!fj.oneway && lanes.is_multiple_of(2)).then_some(lanes / 2);
            let lane_dash = dashed_style(class, line_w);
            let draw_lanes = lanes > 2 && sub_len >= lane_dash.on + lane_dash.off;
            let draw_centre = sub_len >= min_sub_len;

            // Sin flechas de retorno (M-5.2): no hay fuente que diga dónde están, y deducirlas del
            // cambio de trazo las ponía en carreteras que no las tienen, en un solo sentido y a
            // veces montadas unas sobre otras.

            for f in &frames[sub_start..=sub_end] {
                let a = &samples[f.seg_idx];
                let b = &samples[f.seg_idx + 1];
                let lane_w = a.width_m as f64 / lanes as f64;
                for k in 1..lanes {
                    let offset = (k as f64 - 0.5 * lanes as f64) * lane_w;
                    if centre_index != Some(k) {
                        if draw_lanes {
                            push_dashed_mark(
                                mesh, a, b, f.an, f.bn, offset, lane_dash, f.ua, f.ub, 0.4,
                            );
                        }
                    } else if draw_centre {
                        let wear = f.centre_wear;
                        emit_centre_paint(
                            mesh,
                            a,
                            b,
                            f.an,
                            f.bn,
                            offset,
                            kind,
                            class,
                            line_w,
                            f.ua,
                            f.ub,
                            wear,
                        );
                    }
                }
            }
            j += 1;
        }
        i += 1;
    }
}

fn emit_edge_runs(
    samples: &[Sample3D],
    frames: &[SegMarkFrame],
    is_left: bool,
    mesh: &mut MeshData,
) {
    let pick = |f: &SegMarkFrame| if is_left { f.edge_l } else { f.edge_r };
    let mut i = 0;
    while i < frames.len() {
        if pick(&frames[i]).is_none() {
            i += 1;
            continue;
        }
        let island_start = i;
        let mut has_solid = pick(&frames[i]) == Some(EdgeMarkKind::Solid);
        while i + 1 < frames.len()
            && frames[i + 1].seg_idx == frames[i].seg_idx + 1
            && pick(&frames[i + 1]).is_some()
        {
            i += 1;
            if pick(&frames[i]) == Some(EdgeMarkKind::Solid) {
                has_solid = true;
            }
        }
        let island_end = i;
        let island_len = samples[frames[island_end].seg_idx + 1].distance_2d
            - samples[frames[island_start].seg_idx].distance_2d;
        let min_island_len = if has_solid {
            let st = dashed_style(frames[island_start].class, frames[island_start].centre_line_w);
            st.on + st.off
        } else {
            EDGE_MOUTH_ON_M + EDGE_MOUTH_OFF_M
        };
        if island_len < min_island_len {
            i += 1;
            continue;
        }

        let mut j = island_start;
        while j <= island_end {
            let kind = pick(&frames[j]).unwrap();
            let sub_start = j;
            while j < island_end && pick(&frames[j + 1]) == Some(kind) {
                j += 1;
            }
            let sub_end = j;
            let sub_len = samples[frames[sub_end].seg_idx + 1].distance_2d
                - samples[frames[sub_start].seg_idx].distance_2d;
            match kind {
                EdgeMarkKind::Solid => {
                    for f in &frames[sub_start..=sub_end] {
                        let a = &samples[f.seg_idx];
                        let b = &samples[f.seg_idx + 1];
                        push_edge_quad_piece(mesh, a, b, f, is_left, 0.0, 1.0);
                    }
                }
                EdgeMarkKind::DashedMouth => {
                    let period = EDGE_MOUTH_ON_M + EDGE_MOUTH_OFF_M;
                    if sub_len >= period {
                        for f in &frames[sub_start..=sub_end] {
                            let a = &samples[f.seg_idx];
                            let b = &samples[f.seg_idx + 1];
                            let len = b.distance_2d - a.distance_2d;
                            if len <= 1e-6 {
                                continue;
                            }
                            let mut k = (a.distance_2d / period).floor();
                            loop {
                                let start = k * period;
                                if start >= b.distance_2d {
                                    break;
                                }
                                let s0 = start.max(a.distance_2d);
                                let s1 = (start + EDGE_MOUTH_ON_M).min(b.distance_2d);
                                if s1 > s0 {
                                    let t0 = (s0 - a.distance_2d) / len;
                                    let t1 = (s1 - a.distance_2d) / len;
                                    push_edge_quad_piece(mesh, a, b, f, is_left, t0, t1);
                                }
                                k += 1.0;
                            }
                        }
                    }
                }
            }
            j += 1;
        }
        i += 1;
    }
}

fn push_edge_quad_piece(
    mesh: &mut MeshData,
    a: &Sample3D,
    b: &Sample3D,
    f: &SegMarkFrame,
    is_left: bool,
    t0: f64,
    t1: f64,
) {
    const LIFT: f64 = 0.015;
    let edge_w = if is_left { f.edge_l_w } else { f.edge_r_w };
    let (pa, pb, inward_sign) = if is_left {
        (f.al, f.bl, 1.0)
    } else {
        (f.ar, f.br, -1.0)
    };
    let ra = a.tangent_xz.perp();
    let rb = b.tangent_xz.perp();
    let lerp_p3 = |p: Point3, q: Point3, t: f64| {
        Point3::new(
            p.x + (q.x - p.x) * t,
            p.y + (q.y - p.y) * t,
            p.z + (q.z - p.z) * t,
        )
    };
    let p0 = lerp_p3(pa, pb, t0);
    let p1 = lerp_p3(pa, pb, t1);
    let r0 = ra.lerp(rb, t0).normalized();
    let r1 = ra.lerp(rb, t1).normalized();
    let u0 = lerp_u(f.ua, f.ub, t0);
    let u1 = lerp_u(f.ua, f.ub, t1);
    let (v0, v1) = marking_v_band(false);
    let pt = |p: Point3, r: Point2, n: [f32; 3], dist: f64| -> [f32; 3] {
        [
            (p.x + r.x * dist * inward_sign) as f32 + n[0] * LIFT as f32,
            p.y as f32 + n[1] * LIFT as f32,
            (p.z + r.z * dist * inward_sign) as f32 + n[2] * LIFT as f32,
        ]
    };
    let inset = f.edge_inset_m;
    mesh.push_quad(
        Vertex { pos: pt(p0, r0, f.an, inset), normal: f.an, uv: [u0, v0] },
        Vertex { pos: pt(p0, r0, f.an, inset + edge_w), normal: f.an, uv: [u0, v1] },
        Vertex { pos: pt(p1, r1, f.bn, inset + edge_w), normal: f.bn, uv: [u1, v1] },
        Vertex { pos: pt(p1, r1, f.bn, inset), normal: f.bn, uv: [u1, v0] },
    );
}

/// Grueso de la línea de detención M-4.1: 0,40 m (Norma 8.2-IC, apartado 4.1, catálogo
/// BOE-A-2025-12199), es decir, 0,20 m a cada lado del eje de la línea.
const STOP_BAR_DEPTH_M: f64 = 0.40;
const STOP_BAR_HALF_DEPTH_M: f64 = STOP_BAR_DEPTH_M * 0.5;

/// Franja de la línea de detención (M-4.1): ancho de la calzada entera si es de doble sentido, y
/// solo el carril del ramal si es de un sentido (el de más a la derecha). Devuelve el
/// desplazamiento del centro de la franja a la derecha del sentido de la marcha y su ancho.
fn stop_bar_span(width_m: f64, lanes: usize, oneway: bool) -> (f64, f64) {
    if !oneway {
        return (0.0, width_m);
    }
    let lane_w = width_m / lanes.max(1) as f64;
    (0.5 * width_m - 0.5 * lane_w, lane_w)
}

/// Approaching lane span for explicit STOP / give-way markings: full carriageway on one-way or
/// narrow streets, and the right-hand approaching lane on wider two-way roads.
fn approach_lane_span(width_m: f64, lanes: usize, oneway: bool) -> (f64, f64) {
    if oneway {
        return (0.0, width_m);
    }
    if lanes >= 2 && width_m >= 5.0 {
        let lane_w = width_m * 0.5;
        return (0.25 * width_m, lane_w);
    }
    (0.0, width_m)
}

/// Distancia de la línea de detención al nudo, medida sobre el eje (M-4.1, Norma 8.2-IC).
const STOP_LINE_SET_BACK_M: f64 = 5.15;

/// Vías en las que se pinta línea de detención en un nudo.
fn is_stop_road_kind(kind: HighwayKind) -> bool {
    matches!(
        kind,
        HighwayKind::Residential
            | HighwayKind::Tertiary
            | HighwayKind::Secondary
            | HighwayKind::Unclassified
    )
}

/// Pinta una línea de detención a 5,15 m de cada nudo aislado, o a 1,5 m por fuera de la boca
/// de una plataforma de cruce agrupada, omitiendo glorietas y bocas ya reguladas con STOP o ceda.
#[allow(clippy::too_many_arguments)]
fn emit_stop_bars(
    samples: &[Sample3D],
    junction_nodes: &[(Point2, f64)],
    platforms: &[PlatformSpec],
    grid: &RoadSpatialGrid<'_>,
    street: &StreetAnnotations,
    is_main_corridor: bool,
    regulated_mouths: &[Point2],
    mesh: &mut MeshData,
) {
    let n = samples.len();
    let skip_bar = |m: &Sample3D| -> bool {
        let p = m.pos.xz();
        street.road_tags(m.way_id).roundabout
            || regulated_mouths.iter().any(|r| r.dist(p) <= 18.0)
            || overlapped_by_priority_asphalt(
                p,
                m.tangent_xz,
                m.edge_idx,
                road_class(m.kind),
                m.width_m as f64 * 0.5,
                is_main_corridor,
                grid,
                junction_nodes,
                0.25,
            )
    };

    // No bar on a zebra crossing: the crossing is the mouth's line there.
    let on_a_crossing = |m: &Sample3D| street.crossings.iter().any(|c| c.dist(m.pos.xz()) < 3.2);

    for &(jp, _) in junction_nodes {
        if point_in_any_platform(jp, platforms, 0.5) {
            continue;
        }
        let nearest = (0..n)
            .filter(|&i| samples[i].pos.xz().dist(jp) <= 1.5)
            .min_by(|&p, &q| {
                samples[p]
                    .pos
                    .xz()
                    .dist(jp)
                    .total_cmp(&samples[q].pos.xz().dist(jp))
            });
        let Some(j) = nearest else {
            continue;
        };
        let at_node = &samples[j];
        if at_node.surface != RoadSurfaceType::Asphalt
            || at_node.width_m < 4.8
            || !is_stop_road_kind(at_node.kind)
            || street.road_tags(at_node.way_id).roundabout
            || !yields_to_another_road(
                jp,
                3.0,
                at_node.edge_idx,
                give_way_rank(at_node.kind),
                is_main_corridor,
                grid,
            )
        {
            continue;
        }
        let node_d = at_node.distance_2d;
        for step in [-1_isize, 1] {
            // Hacia atrás (`step` -1) el conductor llega por el sentido de las muestras; hacia
            // delante, en sentido contrario.
            let target = node_d + step as f64 * STOP_LINE_SET_BACK_M;
            let mut k = j as isize;
            loop {
                let next = k + step;
                if next < 0 || next >= n as isize {
                    break;
                }
                let (ka, kb) = (&samples[k as usize], &samples[next as usize]);
                if junction_nodes
                    .iter()
                    .any(|&(p, _)| p != jp && kb.pos.xz().dist(p) <= 1.5)
                {
                    break;
                }
                let span = kb.distance_2d - ka.distance_2d;
                let reached = if step < 0 {
                    kb.distance_2d <= target
                } else {
                    kb.distance_2d >= target
                };
                if reached {
                    if span.abs() > 1e-6 {
                        let t = ((target - ka.distance_2d) / span).clamp(0.0, 1.0);
                        let m = lerp_sample_3d(ka, kb, t);
                        // A bar belongs to the road that ends at the junction. Where the samples
                        // walk onto the through road's own carriageway, the approaching arm is the
                        // one the driver comes from: if that arm runs on through the junction this
                        // is not his stop, it is the through road's paint.
                        if !point_in_any_platform(m.pos.xz(), platforms, 0.2)
                            && !skip_bar(&m)
                            && !on_a_crossing(&m)
                            && !(m.edge_idx != at_node.edge_idx
                                && keeps_through(jp, jp - m.pos.xz(), grid))
                        {
                            emit_one_stop_bar(mesh, &m, grid, step > 0);
                        }
                    }
                    break;
                }
                k = next;
            }
        }
    }

    if n < 2 || platforms.is_empty() {
        return;
    }
    const MOUTH_SET_BACK_M: f64 = 1.5;
    for spec in platforms {
        let reach = spec
            .hull
            .iter()
            .map(|p| p.dist(spec.center))
            .fold(0.0_f64, f64::max);
        let mut last_mouth_d = f64::NEG_INFINITY;
        for k in 0..n - 1 {
            let in_a = point_in_hull(samples[k].pos.xz(), &spec.hull, 0.05);
            let in_b = point_in_hull(samples[k + 1].pos.xz(), &spec.hull, 0.05);
            if in_a == in_b {
                continue;
            }
            let mut lo = 0.0_f64;
            let mut hi = 1.0_f64;
            for _ in 0..10 {
                let mid = 0.5 * (lo + hi);
                let p = samples[k].pos.xz().lerp(samples[k + 1].pos.xz(), mid);
                let in_mid = point_in_hull(p, &spec.hull, 0.05);
                if in_mid == in_a {
                    lo = mid;
                } else {
                    hi = mid;
                }
            }
            let cross_t = 0.5 * (lo + hi);
            let cross_d =
                samples[k].distance_2d + (samples[k + 1].distance_2d - samples[k].distance_2d) * cross_t;
            if cross_d - last_mouth_d < 3.0 {
                continue;
            }
            let (step, reversed, start_idx) = if !in_a && in_b {
                (-1_isize, false, k as isize)
            } else {
                (1_isize, true, (k + 1) as isize)
            };
            let target = cross_d + step as f64 * MOUTH_SET_BACK_M;
            let mut idx = start_idx;
            while idx >= 0 && idx < n as isize {
                let next = idx + step;
                if next < 0 || next >= n as isize {
                    break;
                }
                let (ka, kb) = (&samples[idx as usize], &samples[next as usize]);
                let reached = if step < 0 {
                    kb.distance_2d <= target
                } else {
                    kb.distance_2d >= target
                };
                if reached {
                    let span = kb.distance_2d - ka.distance_2d;
                    if span.abs() > 1e-6 {
                        let t = ((target - ka.distance_2d) / span).clamp(0.0, 1.0);
                        let m = lerp_sample_3d(ka, kb, t);
                        let approaching = !reversed || !m.oneway;
                        if approaching
                            && m.surface == RoadSurfaceType::Asphalt
                            && m.width_m >= 4.8
                            && is_stop_road_kind(m.kind)
                            && !point_in_any_platform(m.pos.xz(), platforms, 0.2)
                            && !skip_bar(&m)
                            && !on_a_crossing(&m)
                            && yields_to_another_road(
                                spec.center,
                                reach,
                                m.edge_idx,
                                give_way_rank(m.kind),
                                is_main_corridor,
                                grid,
                            )
                        {
                            emit_one_stop_bar(mesh, &m, grid, reversed);
                            last_mouth_d = cross_d;
                        }
                    }
                    break;
                }
                idx = next;
            }
        }
    }
}

/// Whether a road meeting others within `radius_m` of `p` gives way there: another asphalt road
/// of a higher class reaches the junction, or, for a branch, the route itself does. A stop line
/// belongs to the road that yields: painted on every road at every node, it crossed the route at
/// each track that left it.
fn yields_to_another_road(
    p: Point2,
    radius_m: f64,
    own_edge_idx: usize,
    own_rank: u8,
    own_is_main: bool,
    grid: &RoadSpatialGrid<'_>,
) -> bool {
    let probes = [
        p,
        Point2::new(p.x + radius_m, p.z),
        Point2::new(p.x - radius_m, p.z),
        Point2::new(p.x, p.z + radius_m),
        Point2::new(p.x, p.z - radius_m),
    ];
    probes.iter().any(|q| {
        grid.candidates_at(q.x, q.z).iter().any(|&seg_idx| {
            let seg = &grid.segments[seg_idx as usize];
            if seg.edge_idx == own_edge_idx || !seg.is_asphalt {
                return false;
            }
            let higher = seg.priority > own_rank || (seg.is_main && !own_is_main);
            higher && {
                let (d, _, _) = closest_point_on_segment(p, seg.a.xz(), seg.b.xz());
                d <= radius_m + seg.half_width
            }
        })
    })
}

/// One M-4.1 bar across the lane the driver uses, 0,40 m deep, perpendicular to the approach.
/// `reversed` is set when the driver comes from the other side of the sample order.
fn emit_one_stop_bar(mesh: &mut MeshData, m: &Sample3D, grid: &RoadSpatialGrid<'_>, reversed: bool) {
    if near_other_road(m.pos.xz(), m.edge_idx, grid, 0.25) {
        return;
    }
    let fwd = if reversed {
        Point2::new(-m.tangent_xz.x, -m.tangent_xz.z)
    } else {
        m.tangent_xz
    };
    let rgt = fwd.perp();
    let (centre, span) = stop_bar_span(m.width_m as f64, m.lanes.max(1) as usize, m.oneway);
    let bar_c = Point3::new(
        m.pos.x + rgt.x * centre,
        m.pos.y + 0.018,
        m.pos.z + rgt.z * centre,
    );
    let normal = surface_normal(m, 0.0);
    let u0 = (m.distance_3d / MARKING_UV_TILE_M) as f32;
    let u1 = ((m.distance_3d + span) / MARKING_UV_TILE_M) as f32;
    push_flat_mark_quad(
        mesh,
        bar_c,
        m,
        fwd,
        rgt,
        normal,
        STOP_BAR_HALF_DEPTH_M,
        span * 0.5,
        false,
        u0,
        u1,
        true,
    );
}

/// Trazo y vano de la línea discontinua de ceda el paso M-4.2: 0,50 m / 0,50 m, grueso 0,40 m
/// (Norma 8.2-IC, apartado 4.2, marca M-4.2).
const GIVE_WAY_DASH_W_M: f64 = 0.50;
const GIVE_WAY_GAP_W_M: f64 = 0.50;

/// Dashed give-way transverse line (M-4.2): 0.40 m deep with 0.50 m white dashes and 0.50 m gaps.
#[allow(clippy::too_many_arguments)]
fn emit_give_way_line(
    mesh: &mut MeshData,
    center: Point3,
    sample: &Sample3D,
    fwd: Point2,
    right: Point2,
    normal: [f32; 3],
    span: f64,
    dist_m: f64,
) {
    let step = GIVE_WAY_DASH_W_M + GIVE_WAY_GAP_W_M;
    let half_span = (span * 0.5 - 0.15).max(0.3);
    let count = ((half_span * 2.0 + GIVE_WAY_GAP_W_M) / step).floor() as i32;
    if count < 1 {
        return;
    }
    for i in 0..count {
        let lat = (i as f64 - (count - 1) as f64 * 0.5) * step;
        let dc = Point3::new(center.x + right.x * lat, center.y, center.z + right.z * lat);
        let u0 = ((dist_m + lat + half_span) / MARKING_UV_TILE_M) as f32;
        let u1 = ((dist_m + lat + half_span + GIVE_WAY_DASH_W_M) / MARKING_UV_TILE_M) as f32;
        push_flat_mark_quad(
            mesh,
            dc,
            sample,
            fwd,
            right,
            normal,
            STOP_BAR_HALF_DEPTH_M,
            GIVE_WAY_DASH_W_M * 0.5,
            false,
            u0,
            u1,
            true,
        );
    }
}

/// Dimensiones del rótulo STOP en calzada M-6.4 (Norma 8.2-IC, apartado 6.4, vías con
/// `VM <= 60 km/h` y aproximaciones urbanas/travesías): altura 1,60 m y anchura total 2,09 m.
const STOP_WORD_HEIGHT_M: f64 = 1.60;
const STOP_WORD_WIDTH_M: f64 = 2.09;

/// Procedural pavement word "STOP" (M-6.4), elongated along `fwd` and readable for the arriving driver.
#[allow(clippy::too_many_arguments)]
fn emit_stop_word(
    mesh: &mut MeshData,
    center: Point3,
    sample: &Sample3D,
    fwd: Point2,
    right: Point2,
    normal: [f32; 3],
    lane_w: f64,
    dist_m: f64,
) {
    const SX: f64 = 0.22;
    const SY: f64 = 0.16;
    let word_w = STOP_WORD_WIDTH_M.min((lane_w - 0.5).max(1.1));
    let char_w = word_w / 4.54;
    let gap = 0.18 * char_w;

    let rects_for = |ch: char| -> &'static [[f64; 4]] {
        match ch {
            'S' => &[
                [0.0, 1.0 - SY, 1.0, 1.0],
                [0.0, 0.5 + 0.5 * SY, SX, 1.0 - SY],
                [0.0, 0.5 - 0.5 * SY, 1.0, 0.5 + 0.5 * SY],
                [1.0 - SX, SY, 1.0, 0.5 - 0.5 * SY],
                [0.0, 0.0, 1.0, SY],
            ],
            'T' => &[
                [0.0, 1.0 - SY, 1.0, 1.0],
                [0.5 - 0.5 * SX, 0.0, 0.5 + 0.5 * SX, 1.0 - SY],
            ],
            'O' => &[
                [0.0, 1.0 - SY, 1.0, 1.0],
                [0.0, 0.0, 1.0, SY],
                [0.0, SY, SX, 1.0 - SY],
                [1.0 - SX, SY, 1.0, 1.0 - SY],
            ],
            'P' => &[
                [0.0, 0.0, SX, 1.0],
                [SX, 1.0 - SY, 1.0, 1.0],
                [SX, 0.5 - 0.5 * SY, 1.0, 0.5 + 0.5 * SY],
                [1.0 - SX, 0.5 + 0.5 * SY, 1.0, 1.0 - SY],
            ],
            _ => &[],
        }
    };

    let mut rect_seq = 0usize;
    for (idx, ch) in ['S', 'T', 'O', 'P'].into_iter().enumerate() {
        let lx0 = -0.5 * word_w + idx as f64 * (char_w + gap);
        for &[u0, v0, u1, v1] in rects_for(ch) {
            let r_off = lx0 + 0.5 * (u0 + u1) * char_w;
            let f_off = (0.5 * (v0 + v1) - 0.5) * STOP_WORD_HEIGHT_M;
            let rc = Point3::new(
                center.x + right.x * r_off + fwd.x * f_off,
                center.y,
                center.z + right.z * r_off + fwd.z * f_off,
            );
            let half_len = 0.5 * (v1 - v0) * STOP_WORD_HEIGHT_M;
            let half_w = 0.5 * (u1 - u0) * char_w;
            let u_along_fwd = half_len >= half_w;
            let span_m = if u_along_fwd { 2.0 * half_len } else { 2.0 * half_w };
            let tex_u0 = ((dist_m + rect_seq as f64 * 1.37) / MARKING_UV_TILE_M) as f32;
            let tex_u1 = tex_u0 + (span_m / MARKING_UV_TILE_M) as f32;
            push_flat_mark_quad(
                mesh,
                rc,
                sample,
                fwd,
                right,
                normal,
                half_len,
                half_w,
                u_along_fwd,
                tex_u0,
                tex_u1,
                true,
            );
            rect_seq += 1;
        }
    }
}

#[allow(clippy::too_many_arguments)]
fn push_flat_mark_quad(
    mesh: &mut MeshData,
    center: Point3,
    sample: &Sample3D,
    fwd: Point2,
    right: Point2,
    normal: [f32; 3],
    half_len: f64,
    half_w: f64,
    u_along_fwd: bool,
    u0: f32,
    u1: f32,
    worn: bool,
) {
    const LIFT: f64 = 0.018;
    let (v0, v1) = marking_v_band(worn);
    let corner = |fwd_sign: f64, right_sign: f64| -> [f32; 3] {
        let x = center.x + fwd.x * half_len * fwd_sign + right.x * half_w * right_sign;
        let z = center.z + fwd.z * half_len * fwd_sign + right.z * half_w * right_sign;
        [
            x as f32,
            mark_y(sample, x, z, LIFT) as f32,
            z as f32,
        ]
    };
    let al = corner(-1.0, -1.0);
    let ar = corner(-1.0, 1.0);
    let br = corner(1.0, 1.0);
    let bl = corner(1.0, -1.0);
    let (uv_al, uv_ar, uv_br, uv_bl) = if u_along_fwd {
        ([u0, v0], [u0, v1], [u1, v1], [u1, v0])
    } else {
        ([u0, v0], [u1, v0], [u1, v1], [u0, v1])
    };
    mesh.push_quad(
        Vertex { pos: al, normal, uv: uv_al },
        Vertex { pos: ar, normal, uv: uv_ar },
        Vertex { pos: br, normal, uv: uv_br },
        Vertex { pos: bl, normal, uv: uv_bl },
    );
}

/// Paso de peatones (cebra) M-4.3: bandas de 0,50 m, huecos de 0,50 m y longitud paralela al
/// eje de 4,00 m (Norma 8.2-IC, apartado 4.3, marca M-4.3).
const ZEBRA_BAND_W_M: f64 = 0.50;
const ZEBRA_GAP_W_M: f64 = 0.50;
const ZEBRA_HALF_LENGTH_M: f64 = 2.00;

/// Zebra crossing (M-4.3): 0.5 m white bands with 0.5 m gaps, parallel to the road axis and
/// spanning the full carriageway width, 4 m deep in the direction of travel.
#[allow(clippy::too_many_arguments)]
fn emit_zebra_stripes(
    mesh: &mut MeshData,
    center: Point3,
    sample: &Sample3D,
    fwd: Point2,
    right: Point2,
    normal: [f32; 3],
    width_m: f32,
    dist_m: f64,
) {
    let half_width = width_m as f64 * 0.5;
    let lifted = Point3::new(center.x, center.y + 0.018, center.z);
    let mut lat = -half_width + ZEBRA_BAND_W_M * 0.5;
    let mut stripe_idx = 0usize;
    while lat + ZEBRA_BAND_W_M * 0.5 <= half_width {
        let bc = Point3::new(lifted.x + right.x * lat, lifted.y, lifted.z + right.z * lat);
        // Stripes inside the driven carriageway get tire wear; curb-side bands stay fresher.
        let in_wheel_zone = width_m < 4.5 || lat.abs() <= half_width - 0.85;
        let u0 = ((dist_m + stripe_idx as f64 * 2.47) / MARKING_UV_TILE_M) as f32;
        let u1 = u0 + ((2.0 * ZEBRA_HALF_LENGTH_M) / MARKING_UV_TILE_M) as f32;
        push_flat_mark_quad(
            mesh,
            bc,
            sample,
            fwd,
            right,
            normal,
            ZEBRA_HALF_LENGTH_M,
            ZEBRA_BAND_W_M * 0.5,
            true,
            u0,
            u1,
            in_wheel_zone,
        );
        lat += ZEBRA_BAND_W_M + ZEBRA_GAP_W_M;
        stripe_idx += 1;
    }
}

/// Painted give-way triangles: 0.5 m bases on the stop line, 0.6 m apart, with apexes pointing
/// at the approaching driver.
#[allow(clippy::too_many_arguments)]
fn emit_give_way_triangles(
    mesh: &mut MeshData,
    center: Point3,
    sample: &Sample3D,
    apex: Point2,
    right: Point2,
    normal: [f32; 3],
    width_m: f32,
    dist_m: f64,
) {
    const BASE_W: f64 = 0.5;
    const HEIGHT: f64 = 0.6;
    const STEP: f64 = 1.0;
    let half = width_m as f64 * 0.5 - 0.2;
    let count = (half * 2.0 / STEP).floor() as i32;
    if count < 1 {
        return;
    }
    let (v0, v1) = marking_v_band(true);
    for i in 0..count {
        let lat = (i as f64 - (count - 1) as f64 * 0.5) * STEP;
        let u0 = ((dist_m + i as f64 * STEP) / MARKING_UV_TILE_M) as f32;
        let u_span = (BASE_W / MARKING_UV_TILE_M) as f32;
        mesh.push_tri(
            Vertex {
                pos: give_way_vertex(center, sample, apex, right, 0.0, lat - BASE_W * 0.5),
                normal,
                uv: [u0, v0],
            },
            Vertex {
                pos: give_way_vertex(center, sample, apex, right, HEIGHT, lat),
                normal,
                uv: [u0 + 0.5 * u_span, v1],
            },
            Vertex {
                pos: give_way_vertex(center, sample, apex, right, 0.0, lat + BASE_W * 0.5),
                normal,
                uv: [u0 + u_span, v0],
            },
        );
    }
}

/// Vértice de un triángulo de ceda el paso, con la altura del firme en su punto.
fn give_way_vertex(
    center: Point3,
    sample: &Sample3D,
    apex: Point2,
    right: Point2,
    along: f64,
    side: f64,
) -> [f32; 3] {
    let x = center.x + apex.x * along + right.x * side;
    let z = center.z + apex.z * along + right.z * side;
    [x as f32, mark_y(sample, x, z, 0.018) as f32, z as f32]
}

fn nearest_junction_dist(p: Point2, junction_nodes: &[(Point2, f64)]) -> Option<(Point2, f64)> {
    let mut best: Option<(Point2, f64)> = None;
    for &(jp, _) in junction_nodes {
        let d = p.dist(jp);
        if best.is_none_or(|(_, bd)| d < bd) {
            best = Some((jp, d));
        }
    }
    best
}

fn near_junction(
    p: Point2,
    junction_nodes: &[(Point2, f64)],
    width_scale: f64,
    extra_pad: f64,
) -> bool {
    junction_nodes
        .iter()
        .any(|&(jp, j_width)| p.dist(jp) <= j_width * width_scale + extra_pad)
}

fn far_from_all_junctions(
    p0: Point2,
    p1: Point2,
    junction_nodes: &[(Point2, f64)],
    min_dist: f64,
) -> bool {
    junction_nodes
        .iter()
        .all(|&(jp, _)| p0.dist(jp) >= min_dist && p1.dist(jp) >= min_dist)
}

/// Interpolated corridor sample nearest to `p`, or `None` when `p` lies off this carriageway.
fn corridor_sample_near(samples: &[Sample3D], p: Point2) -> Option<Sample3D> {
    let mut best: Option<(f64, usize, f64)> = None;
    for (i, w) in samples.windows(2).enumerate() {
        let (d, t, _) = closest_point_on_segment(p, w[0].pos.xz(), w[1].pos.xz());
        if best.is_none_or(|(bd, _, _)| d < bd) {
            best = Some((d, i, t));
        }
    }
    let (d, i, t) = best?;
    let s = lerp_sample_3d(&samples[i], &samples[i + 1], t);
    (d <= s.width_m as f64 * 0.5 + 0.2).then_some(s)
}

fn corridor_sample_idx_near(samples: &[Sample3D], p: Point2) -> Option<usize> {
    let mut best: Option<(f64, usize)> = None;
    for (i, s) in samples.iter().enumerate() {
        let d = s.pos.xz().dist(p);
        if best.is_none_or(|(bd, _)| d < bd) {
            best = Some((d, i));
        }
    }
    let (d, i) = best?;
    (d <= samples[i].width_m as f64 * 0.5 + 0.2).then_some(i)
}

fn corridor_sample_idx_for_point(
    samples: &[Sample3D],
    p: Point2,
    owner_edge: Option<usize>,
) -> Option<usize> {
    let mut best: Option<(f64, usize)> = None;
    for (i, s) in samples.iter().enumerate() {
        if owner_edge.is_some_and(|e| s.edge_idx != e) {
            continue;
        }
        let d = s.pos.xz().dist(p);
        if best.is_none_or(|(bd, _)| d < bd) {
            best = Some((d, i));
        }
    }
    let (d, i) = best?;
    (d <= samples[i].width_m as f64 * 0.5 + 0.4).then_some(i)
}

fn corridor_approach_dir(
    samples: &[Sample3D],
    idx: usize,
    junction_nodes: &[(Point2, f64)],
) -> Point2 {
    let s = &samples[idx];
    if s.oneway {
        return s.tangent_xz;
    }
    let mut best_ahead: Option<f64> = None;
    let mut best_behind: Option<f64> = None;
    for &(jp, _) in junction_nodes {
        for sk in samples {
            if sk.edge_idx != s.edge_idx && (sk.distance_2d - s.distance_2d).abs() > 30.0 {
                continue;
            }
            if sk.pos.xz().dist(jp) <= 2.0 {
                let dd = sk.distance_2d - s.distance_2d;
                if dd > 0.5 {
                    best_ahead = Some(best_ahead.map_or(dd, |b| b.min(dd)));
                } else if dd < -0.5 {
                    best_behind = Some(best_behind.map_or(-dd, |b| b.min(-dd)));
                }
            }
        }
    }
    match (best_ahead, best_behind) {
        (Some(a), Some(b)) => {
            if a <= b {
                s.tangent_xz
            } else {
                Point2::new(-s.tangent_xz.x, -s.tangent_xz.z)
            }
        }
        (Some(_), None) => s.tangent_xz,
        (None, Some(_)) => Point2::new(-s.tangent_xz.x, -s.tangent_xz.z),
        (None, None) => {
            if idx == 0 || s.distance_2d <= 12.0 {
                Point2::new(-s.tangent_xz.x, -s.tangent_xz.z)
            } else {
                s.tangent_xz
            }
        }
    }
}

#[allow(clippy::too_many_arguments)]
fn resolve_regulated_mouth_sample(
    samples: &[Sample3D],
    idx: usize,
    point: Point2,
    junction_nodes: &[(Point2, f64)],
    platforms: &[PlatformSpec],
    grid: &RoadSpatialGrid<'_>,
    is_main_corridor: bool,
    force_outside_other_road: bool,
) -> Option<(usize, Sample3D, Point2)> {
    let s = &samples[idx];
    let approach_dir = corridor_approach_dir(samples, idx, junction_nodes);
    let forward_aligned = approach_dir.dot(s.tangent_xz) >= 0.0;
    // A one-way edge starting right at a junction node is an exit, never an entry.
    if s.oneway
        && idx == 0
        && (point_in_any_platform(s.pos.xz(), platforms, 0.3)
            || junction_nodes.iter().any(|&(jp, _)| s.pos.xz().dist(jp) <= 1.5))
    {
        return None;
    }

    let step: isize = if forward_aligned { -1 } else { 1 };
    let origin_d = s.distance_2d;
    let needs_shift = force_outside_other_road
        || point_in_any_platform(point, platforms, 0.3)
        || overlapped_by_priority_asphalt(
            point,
            s.tangent_xz,
            s.edge_idx,
            road_class(s.kind),
            s.width_m as f64 * 0.5,
            is_main_corridor,
            grid,
            junction_nodes,
            0.3,
        );
    if !needs_shift {
        return Some((idx, s.clone(), approach_dir));
    }

    let mut k = idx as isize;
    while k >= 0 && k < samples.len() as isize {
        let cand = &samples[k as usize];
        if cand.edge_idx != s.edge_idx && (cand.distance_2d - origin_d).abs() > 25.0 {
            return None;
        }
        if (cand.distance_2d - origin_d).abs() > 25.0 {
            return None;
        }
        let cp = cand.pos.xz();
        let clear_platform = !point_in_any_platform(cp, platforms, 0.8);
        let clear_overlap = !overlapped_by_priority_asphalt(
            cp,
            cand.tangent_xz,
            cand.edge_idx,
            road_class(cand.kind),
            cand.width_m as f64 * 0.5,
            is_main_corridor,
            grid,
            junction_nodes,
            0.3,
        );
        let clear_other = !force_outside_other_road || !near_other_road(cp, cand.edge_idx, grid, 0.5);
        if clear_platform && clear_overlap && clear_other {
            return Some((k as usize, cand.clone(), approach_dir));
        }
        k += step;
    }
    None
}

fn sample_upstream_on_edge(
    samples: &[Sample3D],
    start_idx: usize,
    start_sample: &Sample3D,
    approach_dir: Point2,
    dist_m: f64,
) -> Option<Sample3D> {
    let step: isize = if approach_dir.dot(start_sample.tangent_xz) >= 0.0 {
        -1
    } else {
        1
    };
    let origin_d = start_sample.distance_2d;
    let target_d = origin_d + step as f64 * dist_m;
    let mut k = start_idx as isize;
    while k >= 0 && k < samples.len() as isize {
        let next = k + step;
        if next < 0 || next >= samples.len() as isize {
            break;
        }
        let ka = &samples[k as usize];
        let kb = &samples[next as usize];
        if kb.edge_idx != start_sample.edge_idx {
            break;
        }
        let reached = if step < 0 {
            kb.distance_2d <= target_d
        } else {
            kb.distance_2d >= target_d
        };
        if reached {
            let span = kb.distance_2d - ka.distance_2d;
            if span.abs() > 1e-6 {
                let t = ((target_d - ka.distance_2d) / span).clamp(0.0, 1.0);
                return Some(lerp_sample_3d(ka, kb, t));
            }
            return Some(kb.clone());
        }
        k = next;
    }
    None
}

fn is_beyond_segment_end(
    p: Point2,
    sa: Point2,
    sb: Point2,
    t: f64,
    margin_m: f64,
) -> bool {
    let vec = sb - sa;
    let len = vec.norm();
    if len <= 1e-6 {
        return true;
    }
    let dir = vec.scale(1.0 / len);
    (t <= 1e-4 && (p - sa).dot(dir) < -margin_m) || (t >= 1.0 - 1e-4 && (p - sb).dot(dir) > margin_m)
}

#[allow(clippy::too_many_arguments)]
fn overlapped_by_priority_asphalt(
    p: Point2,
    own_tan: Point2,
    own_edge_idx: usize,
    own_class: u8,
    own_hw: f64,
    is_main_corridor: bool,
    grid: &RoadSpatialGrid<'_>,
    junction_nodes: &[(Point2, f64)],
    extra_pad: f64,
) -> bool {
    if is_main_corridor {
        return false;
    }
    for &seg_idx in grid.candidates_at(p.x, p.z) {
        let seg = &grid.segments[seg_idx as usize];
        if seg.edge_idx == own_edge_idx || !seg.is_asphalt {
            continue;
        }
        let higher = seg.is_main
            || seg.class > own_class
            || (seg.class == own_class && seg.half_width > own_hw + 0.15)
            || (seg.class == own_class
                && (seg.half_width - own_hw).abs() <= 0.15
                && seg.edge_idx < own_edge_idx);
        if !higher {
            continue;
        }
        let sa = seg.a.xz();
        let sb = seg.b.xz();
        let (d, t, _) = closest_point_on_segment(p, sa, sb);
        if d > seg.half_width + extra_pad {
            continue;
        }
        let seg_tan = (sb - sa).normalized();
        let collinear_continuation =
            (t <= 1e-4 || t >= 1.0 - 1e-4) && own_tan.dot(seg_tan).abs() > 0.7 && {
                let ep = if t <= 1e-4 { sa } else { sb };
                !near_junction(ep, junction_nodes, 0.5, 1.0) || is_beyond_segment_end(p, sa, sb, t, 0.2)
            };
        if collinear_continuation {
            continue;
        }
        return true;
    }
    false
}

fn other_asphalt_road_at_edge(
    p: Point2,
    own_tan: Point2,
    own_edge_idx: usize,
    is_main_corridor: bool,
    grid: &RoadSpatialGrid<'_>,
    junction_nodes: &[(Point2, f64)],
    extra_pad: f64,
) -> bool {
    for &seg_idx in grid.candidates_at(p.x, p.z) {
        let seg = &grid.segments[seg_idx as usize];
        if seg.edge_idx == own_edge_idx || !seg.is_asphalt {
            continue;
        }
        if is_main_corridor && seg.is_main {
            continue;
        }
        let sa = seg.a.xz();
        let sb = seg.b.xz();
        let (d, t, _) = closest_point_on_segment(p, sa, sb);
        if d > seg.half_width + extra_pad {
            continue;
        }
        // Ignore points strictly behind the endpoint of the side road (the opposite side of a T-junction)
        // as well as collinear degree-2 edge continuations.
        if is_beyond_segment_end(p, sa, sb, t, 0.5) {
            continue;
        }
        if t <= 1e-4 || t >= 1.0 - 1e-4 {
            let ep = if t <= 1e-4 { sa } else { sb };
            let seg_tan = (sb - sa).normalized();
            if own_tan.dot(seg_tan).abs() > 0.85 && !near_junction(ep, junction_nodes, 0.5, 1.0) {
                continue;
            }
        }
        return true;
    }
    false
}

/// Whether an OSM node really sits on `own_edge_idx` and not on a closer carriageway.
fn node_belongs_to_edge(p: Point2, own_edge_idx: usize, grid: &RoadSpatialGrid<'_>) -> bool {
    let mut own = f64::INFINITY;
    let mut closest_other: Option<(f64, usize)> = None;
    for &seg_idx in grid.candidates_at(p.x, p.z) {
        let seg = &grid.segments[seg_idx as usize];
        let (d, _, _) = closest_point_on_segment(p, seg.a.xz(), seg.b.xz());
        if seg.edge_idx == own_edge_idx {
            own = own.min(d);
        } else if closest_other.is_none_or(|(bd, _)| d < bd) {
            closest_other = Some((d, seg.edge_idx));
        }
    }
    match closest_other {
        None => true,
        Some((d, _)) if d < own - 0.05 => false,
        Some((d, idx)) => !(d <= own + 0.05 && idx < own_edge_idx),
    }
}

fn near_other_road(
    p: Point2,
    own_edge_idx: usize,
    grid: &RoadSpatialGrid<'_>,
    extra_pad: f64,
) -> bool {
    for &seg_idx in grid.candidates_at(p.x, p.z) {
        let seg = &grid.segments[seg_idx as usize];
        if seg.edge_idx == own_edge_idx {
            continue;
        }
        let (d, _, _) = closest_point_on_segment(p, seg.a.xz(), seg.b.xz());
        if d <= seg.half_width + extra_pad {
            return true;
        }
    }
    false
}

/// Checks if another road segment passes nearby at the same vertical level (`|dy| < 1.8 m`),
/// distinguishing at-grade junctions from grade-separated underpasses.
fn near_same_level_road(
    p: Point2,
    own_edge_idx: usize,
    own_y: f64,
    grid: &RoadSpatialGrid<'_>,
    extra_pad: f64,
) -> bool {
    for &seg_idx in grid.candidates_at(p.x, p.z) {
        let seg = &grid.segments[seg_idx as usize];
        if seg.edge_idx == own_edge_idx {
            continue;
        }
        let (d, t, _) = closest_point_on_segment(p, seg.a.xz(), seg.b.xz());
        if d <= seg.half_width + extra_pad {
            let seg_y = seg.a.y + (seg.b.y - seg.a.y) * t;
            if (seg_y - own_y).abs() < 1.8 {
                return true;
            }
        }
    }
    false
}

/// Checks if a lower road passes underneath `(p, own_y)` so bridge piers and abutments never drop
/// into a lower carriageway.
fn near_lower_road(
    p: Point2,
    own_edge_idx: usize,
    own_y: f64,
    grid: &RoadSpatialGrid<'_>,
    extra_pad: f64,
) -> bool {
    for &seg_idx in grid.candidates_at(p.x, p.z) {
        let seg = &grid.segments[seg_idx as usize];
        if seg.edge_idx == own_edge_idx {
            continue;
        }
        let (d, t, _) = closest_point_on_segment(p, seg.a.xz(), seg.b.xz());
        if d <= seg.half_width + extra_pad {
            let seg_y = seg.a.y + (seg.b.y - seg.a.y) * t;
            if seg_y < own_y - 0.5 {
                return true;
            }
        }
    }
    false
}

/// Checks whether another drivable road genuinely crosses `p` (on segment `seg_a..seg_b`),
/// ignoring end-to-end edge transitions at degree-2 nodes and parallel tracks or frontage roads
/// that run alongside without intersecting.
#[allow(clippy::too_many_arguments)]
fn near_crossing_road(
    p: Point2,
    seg_a: Point2,
    seg_b: Point2,
    own_tan: Point2,
    own_edge_idx: usize,
    grid: &RoadSpatialGrid<'_>,
    junction_nodes: &[(Point2, f64)],
    extra_pad: f64,
) -> bool {
    let tan = if own_tan.norm() >= 0.5 {
        own_tan
    } else {
        (seg_b - seg_a).normalized()
    };
    for &seg_idx in grid.candidates_at(p.x, p.z) {
        let seg = &grid.segments[seg_idx as usize];
        if seg.edge_idx == own_edge_idx {
            continue;
        }
        let sa = seg.a.xz();
        let sb = seg.b.xz();
        let (d, _, _) = closest_point_on_segment(p, sa, sb);
        if d > seg.half_width + extra_pad {
            continue;
        }
        let shared = [seg_a, seg_b]
            .into_iter()
            .find(|ep| ep.dist(sa) < 0.1 || ep.dist(sb) < 0.1);
        if let Some(node_pos) = shared {
            if !near_junction(node_pos, junction_nodes, 0.5, 1.0) {
                continue;
            }
        }
        let seg_tan = (sb - sa).normalized();
        let parallel = tan.dot(seg_tan).abs() > 0.85;
        let crosses = segment_crossing_2d(seg_a, seg_b, sa, sb).is_some();
        if parallel && !crosses {
            continue;
        }
        return true;
    }
    false
}

/// Whether a road that meets `node` runs on past it: an asphalt arm leaves the junction roughly in
/// the direction of travel (`approach` points towards the junction), so this is the road the
/// others meet and it keeps its markings. A road that ends at the junction has no such arm: it is
/// the one that yields there, and the only one that gets a transverse line.
fn keeps_through(node: Point2, approach: Point2, grid: &RoadSpatialGrid<'_>) -> bool {
    if approach.norm() < 0.5 {
        return false;
    }
    let approach = approach.normalized();
    grid.candidates_at(node.x, node.z).iter().any(|&seg_idx| {
        let seg = &grid.segments[seg_idx as usize];
        if !seg.is_asphalt {
            return false;
        }
        // The arm has to reach the junction, not merely run past it at some distance.
        let (d, _, _) = closest_point_on_segment(node, seg.a.xz(), seg.b.xz());
        if d > 2.0 {
            return false;
        }
        [seg.a.xz(), seg.b.xz()].into_iter().any(|tip| {
            let v = tip - node;
            // About 20°: a wide crossroads is still a crossroads, a gentle Y bends away.
            v.norm() >= 2.5 && v.normalized().dot(approach) > 0.94
        })
    })
}

/// Whether a road may keep its markings across a junction it meets: the road that runs through
/// keeps them (Norma 8.2-IC leaves the centre line of the road with priority intact), the road
/// that ends there stops painting them short of the mouth and lets the other one pass.
fn keeps_markings_at_junction(node: Point2, tan: Point2, grid: &RoadSpatialGrid<'_>) -> bool {
    keeps_through(node, tan, grid)
}

/// Ancho del arcén de grava que se emite a cada lado del firme (m).
const SHOULDER_W: f64 = 0.85;

/// Pendiente máxima del perfil que se dibuja (m/m). Igual que la del solucionador: si es menor
/// que la cuesta real, la línea de la IA se despega de la carretera en los puertos.
const ROUTE_PROFILE_MAX_GRADE: f64 = 0.15;
/// Pasadas del filtro gaussiano de cinco puntos sobre el perfil dibujado.
const ROUTE_PROFILE_PASSES: usize = 6;

/// Smallest vertical curve parameter `Kv` (m) the drawn profile may have.
///
/// The drawn profile is a chain: every way is solved with its own vertical curve and ends where a
/// junction pins its height, and the next way leaves that pin at another grade. The five-point
/// filter rounds each of those corners into a curve of forty metres — a grade change of 5 % in
/// forty metres is `Kv` 800, sharper than whatever the ways were solved with and ten times
/// sharper than a road at 100 km/h — and the car takes every one of them as a bump in the middle
/// of the bend. This is the `Kv` of a mountain road at 70-80 km/h and the same one the solver asks
/// of a secondary road: the drawn profile is no smoother than the road it comes from, and no
/// sharper than a road.
const ROUTE_PROFILE_MIN_KV_M: f64 = 1500.0;

/// Passes of the vertical-curve limit over the drawn profile.
///
/// A pass carries the clamp one vertex further along, so the reach is the vertex spacing (4 m in a
/// bend, 8 m on a straight) times this number: six hundred is well past the two hundred metres a
/// grade change spreads over once it is opened to `Kv` 1500. The limit exits as soon as a pass
/// moves nothing, so a profile that already has its curves costs a couple of passes.
const ROUTE_PROFILE_CURVE_PASSES: usize = 600;

/// How far the drawn profile may end up from the resolved one to open a vertical curve, in metres.
///
/// Opening a grade break is cut and fill: the curve sits above the break on both sides, or below
/// it. What used to hold the fill down was the road itself — the ground beside the carriageway
/// followed the hillside a few metres out, so a metre of fill was a metre of step at the edge of
/// the shoulder — and the furniture standing on that edge, which is dropped when the ground falls
/// away from the road (`SIGN_GROUND_DROP_M`, and `SIGN_CORE_HILLSIDE_DROP_M` for the plates
/// nearest the carriageway). The verge now carries the road: a level strip at its own level, and
/// then the embankment down to the ground at the fill slope (see `HeightConfig::fill_berm_m` and
/// `HeightConfig::fill_slope`), so a metre of fill is a metre of embankment beside the road and
/// the plates stand on the level strip.
///
/// A metre and a half opens a break of fifteen per cent (`Kv · Δg² / 8`) — most of the ones these
/// profiles are made of — which is what took the worst stage from 7,8 cm of bump to 6,3 and the
/// demo loop from 9,5 to 7,6; with the embankment behind it, it no longer costs a step at the
/// shoulder or the plates beside the road. Past that the curve starts to move the ground the
/// solver resolved on purpose (the road under a bridge is pinned, but the hillside is not), and a
/// fill that deep needs a retaining wall or a viaduct, which is a different decision.
const ROUTE_PROFILE_MAX_LIFT_M: f64 = 1.5;

/// How far from a crossing the drawn profile may not be opened, in metres.
///
/// The solver put a deck at the headroom it has to keep, and it lifted or lowered the road that
/// passes under it to the clearance it asks for. Both levels are constraints, not a shape to
/// round: a vertical curve that eats two metres of them puts the two roads inside each other.
const ROUTE_PROFILE_PIN_REACH_M: f64 = 40.0;

/// Stations of the drawn route profile that its vertical curves may not move: the deck of a
/// bridge, and the road near a crossing, above or below it.
///
/// A pinned station keeps whatever the filter drew, which is within centimetres of the solved
/// profile: the clearance the solver found survives the widening of the curves on either side.
pub fn route_profile_pins(
    graph: &RoadGraph,
    centerline: &[CenterlineSample],
    elevations: &ElevationSolution,
) -> Vec<bool> {
    centerline
        .iter()
        .map(|sample| {
            let on_bridge = graph
                .edges
                .get(sample.edge_idx)
                .is_some_and(|edge| edge.bridge || edge.layer > 0);
            on_bridge
                || elevations
                    .crossings
                    .iter()
                    .any(|crossing| crossing.pos.dist(sample.pos) <= ROUTE_PROFILE_PIN_REACH_M)
        })
        .collect()
}

/// Suaviza el perfil vertical del recorrido para dibujarlo, muestreando **por distancia**.
///
/// El recorrido no está muestreado a paso constante: el grafo lo parte cada 4 m en curva y
/// cada 8 m en recta, y en un cruce se juntan las dos densidades. Un filtro que tome los
/// vecinos por índice mete en la media más muestras del lado en que están más juntas y desplaza
/// la rasante dibujada respecto de la resuelta: en una calle que sube al 8 % son 0,2 m de más,
/// y el terreno se estampa contra esa cota, no contra la del firme del solucionador.
/// Cada pasada del kernel [0.15, 0.20, 0.30, 0.20, 0.15] se evalúa en los puntos que están a
/// una malla de paso local a cada lado, interpolando el perfil entre muestras.
///
/// `pinned[i]` marks a station whose height is a constraint (an abutment, the road under a bridge;
/// see [`route_profile_pins`]): the vertical-curve pass leaves it where it is. An empty slice pins
/// nothing.
pub fn smooth_route_profile(raw_y: &[f64], stations: &[f64], pinned: &[bool]) -> Vec<f64> {
    let n = raw_y.len();
    if n < 3 {
        return raw_y.to_vec();
    }
    let at = |values: &[f64], station: f64| -> f64 {
        if station <= stations[0] {
            return values[0];
        }
        if station >= stations[n - 1] {
            return values[n - 1];
        }
        let mut lo = 0;
        while lo + 1 < n && stations[lo + 1] < station {
            lo += 1;
        }
        let span = (stations[lo + 1] - stations[lo]).max(1e-9);
        let t = (station - stations[lo]) / span;
        values[lo] + (values[lo + 1] - values[lo]) * t
    };
    let mut out = raw_y.to_vec();
    for _ in 0..ROUTE_PROFILE_PASSES {
        let prev = out.clone();
        for i in 1..(n - 1) {
            let step = 0.5 * ((stations[i] - stations[i - 1]) + (stations[i + 1] - stations[i]));
            out[i] = 0.15 * at(&prev, stations[i] - 2.0 * step)
                + 0.20 * at(&prev, stations[i] - step)
                + 0.30 * prev[i]
                + 0.20 * at(&prev, stations[i] + step)
                + 0.15 * at(&prev, stations[i] + 2.0 * step);
        }
    }
    // The vertical curves open the grade breaks, but a profile made of way profiles still carries
    // their saw: a few centimetres of fall and rise every ten or twenty metres, which the car takes
    // as a rumble and which the high-pass of `audit` measures. A gaussian by distance takes it off,
    // here, over the whole route, so the window only shrinks at the ends of the route: a way of the
    // route smoothed on its own leaves a crease where its window shrinks, whatever the way it meets
    // there draws. The grade clamp and the vertical curves below have the last word on the shape.
    smooth_profile_by_distance(&mut out, stations, ROUTE_PROFILE_SMOOTH_SIGMA_M, pinned);
    limit_grade(&mut out, stations, ROUTE_PROFILE_MAX_GRADE, 2);
    // Vertical curves: the grade may not change faster than `Kv` 1500 allows, which is what makes
    // the profile a road instead of a chain of way profiles. The grade clamp above leaves a slope
    // break where it stops clamping, and the filter above cannot lengthen a curve, so this last
    // pass is the one that opens them.
    //
    // The fence it may not leave is the resolved profile with its own grade limit applied. A solved
    // profile carries a step where a junction came out of the ground solver above one of its
    // approaches, and fencing against the raw heights would pull the drawn profile back onto that
    // step — the one thing the passes above have just taken out. Grading the reference first keeps
    // the fence doing its job (a curve is cut and fill, and the fill is bounded) without putting a
    // wall back into the road.
    let mut fence = raw_y.to_vec();
    limit_grade(&mut fence, stations, ROUTE_PROFILE_MAX_GRADE, 2);
    let spacings: Vec<f64> = stations.windows(2).map(|w| (w[1] - w[0]).max(0.1)).collect();
    limit_vertical_curvature(
        &mut out,
        &spacings,
        ROUTE_PROFILE_MIN_KV_M,
        pinned,
        ROUTE_PROFILE_CURVE_PASSES,
        Some((&fence, ROUTE_PROFILE_MAX_LIFT_M)),
    );
    out
}

/// Clamps `ys` to a grade of at most `max_grade` between consecutive stations, `passes` times from
/// each end.
///
/// The ends are constraints and stay where they are: they are the two stations of the route the car
/// starts and finishes on, and a way the route leaves. What the pass bounds is everything between
/// them, which is what the wheels run on.
fn limit_grade(ys: &mut [f64], stations: &[f64], max_grade: f64, passes: usize) {
    let n = ys.len();
    if n < 3 || stations.len() != n || !(max_grade > 0.0) {
        return;
    }
    for _ in 0..passes {
        for i in 1..(n - 1) {
            let max_step = max_grade * (stations[i] - stations[i - 1]).max(0.5);
            ys[i] = ys[i].clamp(ys[i - 1] - max_step, ys[i - 1] + max_step);
        }
        for i in (1..(n - 1)).rev() {
            let max_step = max_grade * (stations[i + 1] - stations[i]).max(0.5);
            ys[i] = ys[i].clamp(ys[i + 1] - max_step, ys[i + 1] + max_step);
        }
    }
}

/// Standard deviation of the gaussian that smooths the drawn profile by distance, in metres.
///
/// The vertical curves open a grade break over the reach the fill may carry, but the profile they
/// are drawn from is still a chain of way profiles, with the saw the solver gives each of them. This
/// is the width the core has always smoothed a way's solved profile with (see
/// `smooth_way_profile`); over the whole route it takes the saw off the line the car follows
/// without touching the grade of a straight, and it costs a window of twenty-four metres at each
/// end of the route.
const ROUTE_PROFILE_SMOOTH_SIGMA_M: f64 = 8.0;

/// Smooths `ys` with a gaussian of `sigma_m` by station, symmetric about each sample, holding the
/// pinned stations.
///
/// The window is taken in metres, not in samples, because a route is sampled at four metres in a
/// bend and at eight on a straight, and one tap every metre is asked of the profile between the
/// samples so that the window is symmetric whatever the spacing. A straight grade comes out
/// unchanged; the window shrinks towards both ends of the polyline, so the first and last heights
/// stay where they are.
pub fn smooth_profile_by_distance(
    ys: &mut [f64],
    stations: &[f64],
    sigma_m: f64,
    pinned: &[bool],
) {
    let n = ys.len();
    if n < 3 || stations.len() != n || !(sigma_m > 0.0) {
        return;
    }
    let total = stations[n - 1] - stations[0];
    let reach = 3.0 * sigma_m;
    let two_var = 2.0 * sigma_m * sigma_m;
    // Height at `s` by linear interpolation; `hint` walks forward with the queries.
    let at = |values: &[f64], s: f64, hint: &mut usize| -> f64 {
        if s <= stations[0] {
            return values[0];
        }
        if s >= stations[n - 1] {
            return values[n - 1];
        }
        while *hint + 2 < n && stations[*hint + 1] < s {
            *hint += 1;
        }
        while *hint > 0 && stations[*hint] > s {
            *hint -= 1;
        }
        let span = (stations[*hint + 1] - stations[*hint]).max(1e-9);
        let t = ((s - stations[*hint]) / span).clamp(0.0, 1.0);
        values[*hint] + (values[*hint + 1] - values[*hint]) * t
    };
    let src = ys.to_vec();
    let mut hint = 0;
    for i in 1..n - 1 {
        if pinned.get(i).copied().unwrap_or(false) {
            continue;
        }
        let s = stations[i];
        let half = reach.min(s - stations[0]).min(stations[n - 1] - s);
        if half < 0.5 || total < 1e-9 {
            continue;
        }
        let taps = half.floor() as usize;
        let (mut sum, mut wsum) = (src[i], 1.0);
        for k in 1..=taps {
            let d = k as f64;
            let w = (-d * d / two_var).exp();
            sum += w * (at(&src, s - d, &mut hint) + at(&src, s + d, &mut hint));
            wsum += 2.0 * w;
        }
        ys[i] = sum / wsum;
    }
}

/// Altura del terreno en `(x, z)` bajo el entorno de la carretera.
///
/// What the terrain of a tile needs to know about the roads near one point, gathered in a single
/// pass over the spatial grid's candidates.
///
/// The tile samples a height per vertex and each vertex used to walk the same candidate list four
/// times (nearest section, surface under it, platform ceiling, main-road shoulder cap). The four
/// answers are independent, so one walk keeps all of them, with each accumulator updated in the
/// same order it was before, so every height comes out bit for bit the same.
struct RoadScan {
    /// Section that owns the point: index into the grid, distance in plan and position along it.
    nearest: Option<(usize, f64, f64)>,
    /// Highest-priority carriageway covering the point: `(height, distance, half width)`.
    surface: Option<(f64, f64, f64)>,
    /// Strict upper bound for the terrain over any carriageway or shoulder.
    ceiling: Option<f64>,
    /// Cap of the main road's shoulder: `(height, inside the shoulder)`.
    shoulder_cap: Option<(f64, bool)>,
}

impl RoadScan {
    fn at(x: f64, z: f64, grid: &RoadSpatialGrid<'_>) -> Self {
        let p = Point2::new(x, z);
        let mut best_clearance = f64::INFINITY;
        let mut best_class = 0_u8;
        let mut nearest: Option<(usize, f64, f64)> = None;
        let mut best_main_cover: Option<(f64, f64, f64, f64)> = None;
        let mut best_surface: Option<(f64, f64, f64, f64)> = None;
        let mut ceiling: Option<f64> = None;
        let mut cap: Option<(f64, bool, f64)> = None;
        for &seg_idx in grid.candidates_at(x, z) {
            let seg = &grid.segments[seg_idx as usize];
            let (d, t, _) = closest_point_on_segment(p, seg.a.xz(), seg.b.xz());
            let center_y = seg.a.y + (seg.b.y - seg.a.y) * t;
            let center = seg.a.xz().lerp(seg.b.xz(), t);
            let dir = seg.dir;
            let lat = p.sub(center).dot(dir.perp());
            let road_y = center_y + carriageway_offset(seg.bank_rad, seg.oneway, lat);

            // The section that owns the point: the one closest outside its own edge, wide main
            // roads winning over narrow tracks that cross inside it.
            let clearance = d - seg.half_width;
            let better = clearance < best_clearance - 1e-4
                || ((clearance - best_clearance).abs() <= 1e-4 && seg.class > best_class);
            if better {
                best_clearance = clearance;
                best_class = seg.class;
                nearest = Some((seg_idx as usize, d, t));
            }

            // The carriageway covering it, main ones first.
            if seg.is_main
                && d <= seg.half_width + SHOULDER_W
                && best_main_cover.is_none_or(|(_, _, _, best_c)| clearance < best_c)
            {
                best_main_cover = Some((road_y, d, seg.half_width, clearance));
            }
            if best_surface.is_none_or(|(_, _, _, best_c)| clearance < best_c) {
                best_surface = Some((road_y, d, seg.half_width, clearance));
            }

            // The ceiling over any carriageway and its shoulder, so no branch that crosses can
            // pull the terrain above another road.
            let shoulder_edge = seg.half_width + SHOULDER_W;
            let platform_edge = if seg.urban {
                seg.half_width + 2.2
            } else {
                shoulder_edge + 0.3
            };
            if d <= platform_edge {
                let margin = if d <= shoulder_edge { 0.14 } else { 0.08 };
                let limit = road_y - margin;
                ceiling = Some(ceiling.map_or(limit, |cur: f64| cur.min(limit)));
            }

            // The main road's shoulder stops anything overlapping from lifting the ground to its
            // own height.
            if seg.is_main && d <= shoulder_edge + 0.3 {
                let in_shoulder = d <= shoulder_edge;
                if cap.is_none_or(|(_, _, bd)| d < bd) {
                    cap = Some((road_y, in_shoulder, d));
                }
            }
        }
        Self {
            nearest,
            surface: best_main_cover.or(best_surface).map(|(y, d, hw, _)| (y, d, hw)),
            ceiling,
            shoulder_cap: cap.map(|(y, inside, _)| (y, inside)),
        }
    }
}

/// En las vías interurbanas el terreno sigue la sección transversal: se estampa por debajo del
/// firme, baja a la cuneta cuando el arcén queda por debajo del terreno y sube o baja por el
/// talud hasta cortar el terreno natural. En las calles urbanas sigue el cosido suave de antes,
/// que es el que deja las aceras apoyadas.
fn stitched_terrain_height(
    x: f64,
    z: f64,
    terrain: &dyn TerrainSampler,
    grid: &RoadSpatialGrid<'_>,
    scan: &RoadScan,
    verge: &VergeConfig,
) -> f64 {
    let raw_h = terrain.sample_height(x, z);
    let Some((seg_idx, min_dist, closest_t)) = scan.nearest else {
        return raw_h;
    };
    let seg = &grid.segments[seg_idx];
    let p = Point2::new(x, z);
    let center_y = seg.a.y + (seg.b.y - seg.a.y) * closest_t;
    let center = seg.a.xz().lerp(seg.b.xz(), closest_t);
    let dir = seg.dir;
    let right = dir.perp();
    let lat = (p.x - center.x) * right.x + (p.z - center.z) * right.z;

    let shoulder_end = seg.half_width + SHOULDER_W;
    if seg.urban {
        let stamped = center_y + carriageway_offset(seg.bank_rad, seg.oneway, lat) - 0.14;
        let blend_end = seg.half_width + 24.0;
        let outer = seg.half_width + 2.2;
        return if min_dist <= outer {
            stamped.min(raw_h)
        } else if min_dist < blend_end {
            let u = (min_dist - outer) / (blend_end - outer);
            let smooth = u * u * (3.0 - 2.0 * u);
            (stamped + (raw_h - stamped) * smooth).min(raw_h)
        } else {
            raw_h
        };
    }

    if min_dist <= shoulder_end {
        let surface = center_y + carriageway_offset(seg.bank_rad, seg.oneway, lat);
        return (surface - 0.14).min(raw_h);
    }

    let side = if lat >= 0.0 { 1.0 } else { -1.0 };
    let shoulder_lat = side * shoulder_end;
    let shoulder_y =
        center_y + carriageway_offset(seg.bank_rad, seg.oneway, shoulder_lat) - 0.08;
    let ground_at = |u: f64| {
        let lat = side * (shoulder_end + u);
        terrain.sample_height(
            center.x + right.x * lat * seg.bank_rad.cos(),
            center.z + right.z * lat * seg.bank_rad.cos(),
        )
    };
    let section = VergeSection::from_ground(shoulder_y, ground_at, true, verge);
    let h = section.terrain_y(min_dist - shoulder_end, raw_h);
    h.max(other_verge_ground(
        p,
        raw_h,
        seg,
        terrain,
        grid,
        grid.candidates_at(x, z),
        verge,
    ))
}

/// Altura que pide la sección de **otra** vía del cruce en `(x, z)`, si la hay.
///
/// En un cruce, el terreno de un punto lo estampaba sólo la sección de la vía más cercana por
/// holgura al borde, y la cara del talud de la otra quedaba colgando sobre ese hueco: en las
/// laderas, el ramal que entra en desmonte estampa dos metros por debajo de la cara del que va
/// en terraplén. Manda el terreno más alto de las secciones que cubren el punto, de modo que
/// ninguna cara de talud queda por encima del suelo; la plataforma de la otra vía se respeta
/// (no se toca su franja de calzada y arcén, que tienen su propio tope).
fn other_verge_ground(
    p: Point2,
    raw_h: f64,
    own: &SurfaceRoadSegment,
    terrain: &dyn TerrainSampler,
    grid: &RoadSpatialGrid<'_>,
    candidates: &[u32],
    verge: &VergeConfig,
) -> f64 {
    let mut best = f64::NEG_INFINITY;
    for &seg_idx in candidates {
        let seg = &grid.segments[seg_idx as usize];
        // El resto de tramos de la propia vía no son «otra vía»: la rejilla de candidatos de un
        // punto lleva también los tramos vecinos del mismo borde, y tomarlos por otro ramal subía
        // el terreno hasta el del monte (el de un tramo que acaba cerca pide terreno natural en
        // el punto) y borraba la cuneta a lo largo de toda la carretera.
        if std::ptr::eq(seg, own) || seg.edge_idx == own.edge_idx || seg.urban {
            continue;
        }
        let (d, t, _) = closest_point_on_segment(p, seg.a.xz(), seg.b.xz());
        let shoulder_end = seg.half_width + SHOULDER_W;
        let u = d - shoulder_end;
        if u <= 0.0 || u > MAX_VERGE_REACH_M {
            continue;
        }
        let center_y = seg.a.y + (seg.b.y - seg.a.y) * t;
        let center = seg.a.xz().lerp(seg.b.xz(), t);
        let dir = seg.dir;
        let right = dir.perp();
        let lat = (p.x - center.x) * right.x + (p.z - center.z) * right.z;
        let side = if lat >= 0.0 { 1.0 } else { -1.0 };
        let shoulder_y = center_y
            + carriageway_offset(seg.bank_rad, seg.oneway, side * shoulder_end)
            - 0.08;
        let ground_at = |u: f64| {
            let lat = side * (shoulder_end + u);
            terrain.sample_height(
                center.x + right.x * lat * seg.bank_rad.cos(),
                center.z + right.z * lat * seg.bank_rad.cos(),
            )
        };
        let section = VergeSection::from_ground(shoulder_y, ground_at, true, verge);
        best = best.max(section.terrain_y(u, raw_h));
    }
    best
}

/// Superficie de la calzada más cercana en `(x, z)`: cota, distancia en planta y semi-anchura.
///
/// La cota se interpola con el bombeo y el peralte de esa sección, no con la del eje: en una
/// curva peraltada el borde de aguas abajo está 25 cm por debajo del centro, y estampar el
/// terreno con la cota del eje lo dejaba asomar por encima del asfalto.
fn surface_road_at(x: f64, z: f64, grid: &RoadSpatialGrid<'_>) -> Option<(f64, f64, f64)> {
    let candidates = grid.candidates_at(x, z);
    if candidates.is_empty() {
        return None;
    }
    let p = Point2::new(x, z);
    // Dentro de una calzada principal, la principal manda sobre cualquier ramal que se le
    // superpone; fuera de ella decide la holgura libre al borde (`d - half_width`), porque una vía
    // estrecha que cruza en pendiente no debe ganar al eje de la carretera que se está pisando.
    let mut best_main_cover: Option<(f64, f64, f64, f64)> = None;
    let mut best: Option<(f64, f64, f64, f64)> = None;
    for &seg_idx in candidates {
        let seg = &grid.segments[seg_idx as usize];
        let (d, t, _) = closest_point_on_segment(p, seg.a.xz(), seg.b.xz());
        let clearance = d - seg.half_width;
        let center_y = seg.a.y + (seg.b.y - seg.a.y) * t;
        let center = seg.a.xz().lerp(seg.b.xz(), t);
        let dir = seg.dir;
        let lat = p.sub(center).dot(dir.perp());
        let y = center_y + carriageway_offset(seg.bank_rad, seg.oneway, lat);
        if seg.is_main
            && d <= seg.half_width + SHOULDER_W
            && best_main_cover.is_none_or(|(_, _, _, best_c)| clearance < best_c)
        {
            best_main_cover = Some((y, d, seg.half_width, clearance));
        }
        if best.is_none_or(|(_, _, _, best_c)| clearance < best_c) {
            best = Some((y, d, seg.half_width, clearance));
        }
    }
    best_main_cover.or(best).map(|(y, d, hw, _)| (y, d, hw))
}

/// Distancia en planta desde `(x, z)` al borde de la calzada más cercana, si no pasa de `max`.
fn road_edge_distance(x: f64, z: f64, grid: &RoadSpatialGrid<'_>, max: f64) -> Option<f64> {
    let mut best: Option<f64> = None;
    let p = Point2::new(x, z);
    for &seg_idx in grid.candidates_at(x, z) {
        let seg = &grid.segments[seg_idx as usize];
        let (d, _, _) = closest_point_on_segment(p, seg.a.xz(), seg.b.xz());
        let clearance = d - seg.half_width;
        if clearance <= max {
            best = Some(best.map_or(clearance, |b: f64| b.min(clearance)));
        }
    }
    best
}

/// Hasta dónde se persigue el pie de un talud de terraplén al refinar el terreno (m).
const VERGE_REFINE_REACH_M: f64 = 8.0;
/// Margen con el que la rejilla de consulta del refinado ensancha cada tramo (m).
///
/// El refinado solo pregunta por puntos a menos de [`VERGE_REFINE_REACH_M`] del eje de una vía, así
/// que una caja crecida con ese mismo margen contiene siempre el punto de la consulta: no hace
/// falta el margen de decenas de metros con el que se muestrea la altura. Cuanto menor es el
/// margen, menos tramos arrastra la celda de cada punto, y recorrer esa lista es lo que cuesta el
/// refinado.
const REFINE_GRID_PAD_M: f64 = VERGE_REFINE_REACH_M + 0.5;
/// Separación máxima entre la cuerda de una arista del terreno y la sección real (m).
const VERGE_REFINE_TOL_M: f64 = 0.06;
/// Por debajo de esta arista el refinado ya no baja más (m).
const VERGE_MIN_EDGE_M: f64 = 0.7;
/// Arista más corta que deja el afinado por bandas de distancia a la vía (m).
///
/// La banda fina pide un metro; partir una arista de 0,6 m la dejaría en 0,3 y el cociente entre
/// triángulos y detalle deja de compensar.
const GRADE_MIN_EDGE_M: f64 = 0.6;
/// Triángulos que mira de una vez cada tarea del refinado del terreno.
///
/// El refinado decide arista a arista, sin mirar a los triángulos de al lado, así que los
/// triángulos se reparten en trozos y se miran a la vez; el trozo es lo bastante corto para que
/// una baldosa de monte no deje a un hilo esperando al último.
const REFINE_BATCH_TRIANGLES: usize = 48;

/// Returns `true` if a terrain surface point `(x, y, z)` lies horizontally within any road
/// carriageway or shoulder platform and reaches above `road_y - 0.03`.
fn road_surface_intruded(x: f64, y: f64, z: f64, grid: &RoadSpatialGrid<'_>) -> bool {
    let candidates = grid.candidates_at(x, z);
    if candidates.is_empty() {
        return false;
    }
    let p = Point2::new(x, z);
    for &seg_idx in candidates {
        let seg = &grid.segments[seg_idx as usize];
        let (d, t, _) = closest_point_on_segment(p, seg.a.xz(), seg.b.xz());
        if d > seg.half_width + SHOULDER_W {
            continue;
        }
        let center_y = seg.a.y + (seg.b.y - seg.a.y) * t;
        let center = seg.a.xz().lerp(seg.b.xz(), t);
        let dir = seg.dir;
        let lat = p.sub(center).dot(dir.perp());
        let road_y = center_y + carriageway_offset(seg.bank_rad, seg.oneway, lat);
        if y > road_y - 0.03 {
            return true;
        }
    }
    false
}

/// Anchura a lo largo del eje sobre la que se cose una calzada a otra en un cruce o en una
/// duplicación (m). Es la misma transición que se ve en una incorporación real.
const JUNCTION_STITCH_M: f64 = 24.0;

/// Superficie de **otra** calzada que cubre o roza `(x, z)`. Devuelve `(altura, banco, clase,
/// índice de la arista, distancia, semi-anchura)` de la más prioritaria.
fn other_road_surface_at(
    x: f64,
    z: f64,
    own_half_width: f64,
    grid: &RoadSpatialGrid<'_>,
    own_edge: usize,
) -> Option<(f64, f64, u8, usize, f64, f64)> {
    let candidates = grid.candidates_at(x, z);
    if candidates.is_empty() {
        return None;
    }
    let p = Point2::new(x, z);
    let mut best: Option<(f64, f64, u8, usize, f64, f64, bool)> = None;
    for &seg_idx in candidates {
        let seg = &grid.segments[seg_idx as usize];
        if seg.edge_idx == own_edge {
            continue;
        }
        let (d, t, _) = closest_point_on_segment(p, seg.a.xz(), seg.b.xz());
        // Las dos superficies se tocan cuando la separación entre ejes no pasa de la suma de
        // las dos semi-anchuras. Un poco de margen absorbe el redondeo del muestreo.
        if d > seg.half_width + own_half_width + 0.5 {
            continue;
        }
        let center = seg.a.xz().lerp(seg.b.xz(), t);
        let dir = seg.dir;
        let lat = p.sub(center).dot(dir.perp());
        let y = seg.a.y + (seg.b.y - seg.a.y) * t
            + carriageway_offset(seg.bank_rad, seg.oneway, lat);
        let candidate = (
            y,
            seg.bank_rad,
            seg.class,
            seg.edge_idx,
            d,
            seg.half_width,
            seg.is_main,
        );
        best = match best {
            None => Some(candidate),
            Some(current) => {
                // La ruta principal (`is_main`) manda sobre cualquier ramal no suavizado.
                let better = (candidate.6 && !current.6)
                    || (candidate.6 == current.6
                        && (candidate.2 > current.2
                            || (candidate.2 == current.2
                                && (candidate.3 < current.3
                                    || (candidate.3 == current.3 && candidate.4 < current.4)))));
                Some(if better { candidate } else { current })
            }
        };
    }
    best.map(|(y, bank, class, edge_idx, d, hw, _)| (y, bank, class, edge_idx, d, hw))
}

/// Cose una calzada a las vías con las que se solapa: en la boca de un cruce y donde dos ways
/// dibujan la misma carretera (calzadas duplicadas de una vía desdoblada) la cota y el peralte
/// tienen que ser los mismos. Si cada arista resolviera su rasante por su cuenta, el coche caía
/// de una a otra con un escalón de hasta medio metro.
fn stitch_to_other_roads(
    samples: &mut [Sample3D],
    own_edge: usize,
    own_class: u8,
    own_half_width: f64,
    grid: &RoadSpatialGrid<'_>,
    force: bool,
) {
    if samples.len() < 2 {
        return;
    }
    for sample in samples.iter_mut() {
        let s = sample.clone();
        let Some((y_other, bank_other, class_other, edge_other, dist, hw_other)) =
            other_road_surface_at(
                s.pos.x,
                s.pos.z,
                own_half_width,
                grid,
                own_edge,
            )
        else {
            continue;
        };
        let authoritative = force
            || class_other > own_class
            || (class_other == own_class && edge_other < own_edge);
        if !authoritative {
            continue;
        }
        // El cosido se desvanece al alejarse lateralmente del eje de la otra calzada: solo se
        // cose la franja donde las dos superficies se pisan. Vale igual en la boca de un cruce
        // (al final de la arista) que en un cruce que pilla a mitad de camino, donde antes no
        // se cosía nada y quedaban dos calzadas apiladas.
        let lateral_blend = {
            // Todo el ancho en el que los dos firmes se pisan, y un metro de transición fuera.
            // Antes el cosido se desvanecía a lo largo de dos metros desde la suma de las dos
            // semi-anchuras, así que dos calzadas solapadas se quedaban a 20-30 cm una de otra.
            const FADE_M: f64 = 1.0;
            let overlap = own_half_width + hw_other;
            let t = ((overlap + FADE_M - dist) / FADE_M).clamp(0.0, 1.0);
            t * t * (3.0 - 2.0 * t)
        };
        let weight = lateral_blend;
        if weight <= 1e-4 {
            continue;
        }
        // No basta con copiar el peralte de la otra calzada: las dos secciones están giradas
        // una respecto de la otra y el bombeo deja los bordes a distinta altura. Se toma la
        // superficie de la otra vía en el centro y en los dos bordes de esta, y se corrige cada
        // borde con su diferencia. Así la junta queda a ras, no a 20 cm.
        let right = s.tangent_xz.perp();
        let hw = (s.width_m as f64 * 0.5).max(1e-6);
        let left_p = Point2::new(s.pos.x - right.x * hw, s.pos.z - right.z * hw);
        let right_p = Point2::new(s.pos.x + right.x * hw, s.pos.z + right.z * hw);
        let samples_edge = |p: Point2| other_road_surface_at(p.x, p.z, 0.5, grid, own_edge);
        let (Some(_), Some((y_l, _, _, _, _, _)), Some((y_r, _, _, _, _, _))) = (
            other_road_surface_at(s.pos.x, s.pos.z, own_half_width, grid, own_edge),
            samples_edge(left_p),
            samples_edge(right_p),
        ) else {
            sample.pos.y += (y_other - sample.pos.y) * weight;
            sample.bank_rad += (bank_other - sample.bank_rad) * weight;
            continue;
        };
        let target_y = y_other;
        let new_bank = s.bank_rad + (bank_other - s.bank_rad) * weight;
        // Los bordes se corrigen con el peralte ya cosido; si se calculan antes de cambiarlo,
        // el propio cambio de peralte vuelve a torcer la sección.
        let off_l = carriageway_offset(new_bank, s.oneway, -hw);
        let off_r = carriageway_offset(new_bank, s.oneway, hw);
        let lift_l = y_l - target_y - off_l;
        let lift_r = y_r - target_y - off_r;
        sample.pos.y += (target_y - sample.pos.y) * weight;
        sample.bank_rad = new_bank;
        sample.edge_lift_l += (lift_l - sample.edge_lift_l) * weight;
        sample.edge_lift_r += (lift_r - sample.edge_lift_r) * weight;
    }
}

fn signed_area_xz(poly: &[Point2]) -> f64 {
    let n = poly.len();
    let mut area = 0.0;
    for i in 0..n {
        let a = poly[i];
        let b = poly[(i + 1) % n];
        area += a.x * b.z - b.x * a.z;
    }
    0.5 * area
}

fn point_in_triangle_xz(p: Point2, a: Point2, b: Point2, c: Point2) -> bool {
    let c1 = b.sub(a).cross(p.sub(a));
    let c2 = c.sub(b).cross(p.sub(b));
    let c3 = a.sub(c).cross(p.sub(c));
    c1 >= -1e-9 && c2 >= -1e-9 && c3 >= -1e-9
}

fn ear_clip_triangulate_xz(poly: &[Point2]) -> Vec<[usize; 3]> {
    let n = poly.len();
    if n < 3 {
        return Vec::new();
    }
    if n == 3 {
        return vec![[0, 1, 2]];
    }

    let mut remaining: Vec<usize> = (0..n).collect();
    let mut tris = Vec::with_capacity(n - 2);
    let mut guard = n * n + 4;

    while remaining.len() > 3 && guard > 0 {
        guard -= 1;
        let m = remaining.len();
        let mut clipped = false;
        for i in 0..m {
            let prev = remaining[(i + m - 1) % m];
            let curr = remaining[i];
            let next = remaining[(i + 1) % m];
            let a = poly[prev];
            let b = poly[curr];
            let c = poly[next];

            if b.sub(a).cross(c.sub(a)) <= 1e-9 {
                continue;
            }
            let any_inside = remaining.iter().any(|&idx| {
                idx != prev && idx != curr && idx != next && point_in_triangle_xz(poly[idx], a, b, c)
            });
            if !any_inside {
                tris.push([prev, curr, next]);
                remaining.remove(i);
                clipped = true;
                break;
            }
        }
        if !clipped {
            break;
        }
    }
    if remaining.len() == 3 {
        tris.push([remaining[0], remaining[1], remaining[2]]);
    }
    tris
}

fn offset_eaves_outward(poly: &[Point2], overhang: f64) -> Vec<Point2> {
    let n = poly.len();
    let mut out = Vec::with_capacity(n);
    for i in 0..n {
        let prev = poly[(i + n - 1) % n];
        let curr = poly[i];
        let next = poly[(i + 1) % n];
        let e1 = (curr - prev).normalized();
        let e2 = (next - curr).normalized();
        let n1 = Point2::new(e1.z, -e1.x);
        let n2 = Point2::new(e2.z, -e2.x);
        let avg = (n1 + n2).normalized();
        let miter_denom = avg.dot(n1).max(0.45);
        let step = (overhang / miter_denom).min(overhang * 2.0);
        out.push(curr + avg.scale(step));
    }
    out
}

fn is_convex_ccw(poly: &[Point2]) -> bool {
    let n = poly.len();
    if n < 3 {
        return false;
    }
    for i in 0..n {
        let a = poly[i];
        let b = poly[(i + 1) % n];
        let c = poly[(i + 2) % n];
        if (b - a).cross(c - b) <= 1e-6 {
            return false;
        }
    }
    true
}

fn tri_normal(a: [f32; 3], b: [f32; 3], c: [f32; 3]) -> [f32; 3] {
    let ux = b[0] - a[0];
    let uy = b[1] - a[1];
    let uz = b[2] - a[2];
    let vx = c[0] - a[0];
    let vy = c[1] - a[1];
    let vz = c[2] - a[2];
    let mut nx = uy * vz - uz * vy;
    let mut ny = uz * vx - ux * vz;
    let mut nz = ux * vy - uy * vx;
    if ny < 0.0 {
        nx = -nx;
        ny = -ny;
        nz = -nz;
    }
    let len = (nx * nx + ny * ny + nz * nz).sqrt().max(1e-6);
    [nx / len, ny / len, nz / len]
}

/// Appearance of a carriageway: motorways and main roads keep the black asphalt, local
/// streets get the paler worn one and the unpaved OSM surfaces their own look.
pub fn road_surface_material(surface: RoadSurfaceType, kind: HighwayKind) -> MeshMaterial {
    match surface {
        RoadSurfaceType::Asphalt => match kind {
            HighwayKind::Motorway | HighwayKind::Primary | HighwayKind::Raceway => {
                MeshMaterial::Asphalt
            }
            _ => MeshMaterial::AsphaltWorn,
        },
        RoadSurfaceType::Dirt | RoadSurfaceType::Sand => MeshMaterial::Dirt,
        RoadSurfaceType::Gravel => MeshMaterial::Gravel,
        RoadSurfaceType::Cobblestone => MeshMaterial::Setts,
    }
}

/// Material tag of the wall of a building, the name the `.kn5` gives that surface.
///
/// The mesh carries this string and the appearance material: the render, the dressed stone, the
/// rubble and the brick each keep their own mesh so a merged village still paints every wall the
/// way the palette asked.
fn building_wall_name(material: MeshMaterial) -> &'static str {
    match material {
        MeshMaterial::Stone => "stone",
        MeshMaterial::StoneRubble => "stone_rubble",
        MeshMaterial::Brick => "brick",
        MeshMaterial::Concrete => "concrete",
        MeshMaterial::IndustrialWall => "industrial_wall",
        _ => "plaster",
    }
}

/// Red brick of the tall blocks that line a wide town avenue.
const BRICK_TINT: [u8; 3] = [166, 82, 64];

/// Widest carriageway whose edge lies within `max_distance_m` of `p`, and whether a residential
/// street (the urban kind) fronts the building within `URBAN_FRONT_M`.
fn widest_road_near(grid: &RoadSpatialGrid<'_>, p: Point2, max_distance_m: f64) -> (f64, bool) {
    /// A residential street this close to the wall is the street the block fronts; beyond it the
    /// building is set back in its plot and the street does not make it an avenue block.
    const URBAN_FRONT_M: f64 = 12.0;
    let mut widest = 0.0_f64;
    let mut urban_street = false;
    for &seg_idx in grid.candidates_at(p.x, p.z) {
        let seg = &grid.segments[seg_idx as usize];
        let (centre_dist, _, _) = closest_point_on_segment(p, seg.a.xz(), seg.b.xz());
        let edge_dist = centre_dist - seg.half_width;
        if edge_dist <= max_distance_m {
            widest = widest.max(seg.half_width * 2.0);
            urban_street |= seg.urban && edge_dist <= URBAN_FRONT_M;
        }
    }
    (widest, urban_street)
}

fn emit_monument_parapet(poly: &[Point2], roof_y: f64, walls: &mut MeshData) {
    let n = poly.len();
    for i in 0..n {
        let a = poly[i];
        let c = poly[(i + 1) % n];
        let edge = c.sub(a);
        let len = edge.norm();
        if len < 1e-4 {
            continue;
        }
        let out_n = Point2::new(edge.z / len, -edge.x / len);
        let n3 = [out_n.x as f32, 0.0, out_n.z as f32];
        let in_n3 = [-n3[0], 0.0, -n3[2]];
        let segs = ((len / 1.4).round() as usize).max(1);
        for s_idx in 0..segs {
            let t0 = s_idx as f64 / segs as f64;
            let t1 = (s_idx + 1) as f64 / segs as f64;
            let p0 = a.lerp(c, t0);
            let p1 = a.lerp(c, t1);
            let h = if s_idx % 2 == 0 { 0.85 } else { 0.30 };
            let top_y = roof_y + h;
            let u_seg = ((p0.dist(p1)) / 4.0) as f32;
            let v_seg = (h / 3.2) as f32;
            walls.push_quad(
                Vertex { pos: [p0.x as f32, roof_y as f32, p0.z as f32], normal: n3, uv: [0.0, 0.0] },
                Vertex { pos: [p1.x as f32, roof_y as f32, p1.z as f32], normal: n3, uv: [u_seg, 0.0] },
                Vertex { pos: [p1.x as f32, top_y as f32, p1.z as f32], normal: n3, uv: [u_seg, v_seg] },
                Vertex { pos: [p0.x as f32, top_y as f32, p0.z as f32], normal: n3, uv: [0.0, v_seg] },
            );
            walls.push_quad(
                Vertex { pos: [p1.x as f32, roof_y as f32, p1.z as f32], normal: in_n3, uv: [0.0, 0.0] },
                Vertex { pos: [p0.x as f32, roof_y as f32, p0.z as f32], normal: in_n3, uv: [u_seg, 0.0] },
                Vertex { pos: [p0.x as f32, top_y as f32, p0.z as f32], normal: in_n3, uv: [u_seg, v_seg] },
                Vertex { pos: [p1.x as f32, top_y as f32, p1.z as f32], normal: in_n3, uv: [0.0, v_seg] },
            );
        }
    }
    let cap_y = roof_y + 0.08;
    for [i0, i1, i2] in ear_clip_triangulate_xz(poly) {
        let p0 = poly[i0];
        let p1 = poly[i1];
        let p2 = poly[i2];
        walls.push_tri(
            Vertex { pos: [p0.x as f32, cap_y as f32, p0.z as f32], normal: [0.0, 1.0, 0.0], uv: [(p0.x * 0.2) as f32, (p0.z * 0.2) as f32] },
            Vertex { pos: [p1.x as f32, cap_y as f32, p1.z as f32], normal: [0.0, 1.0, 0.0], uv: [(p1.x * 0.2) as f32, (p1.z * 0.2) as f32] },
            Vertex { pos: [p2.x as f32, cap_y as f32, p2.z as f32], normal: [0.0, 1.0, 0.0], uv: [(p2.x * 0.2) as f32, (p2.z * 0.2) as f32] },
        );
    }
}

fn emit_flat_roof(
    poly: &[Point2],
    roof_y: f64,
    parapet_m: f64,
    spans: &[Vec<crate::building_cover::Span>],
    walls: &mut MeshData,
    roof: &mut MeshData,
) {
    let n = poly.len();
    if parapet_m > 0.0 {
        let parapet_top = roof_y + parapet_m;
        for i in 0..n {
            let a = poly[i];
            let c = poly[(i + 1) % n];
            let edge = c.sub(a);
            let len = edge.norm();
            if len < 1e-4 {
                continue;
            }
            let out_n = Point2::new(edge.z / len, -edge.x / len);
            let n3 = [out_n.x as f32, 0.0, out_n.z as f32];
            let v_top = (parapet_m / 3.2) as f32;
            // No parapet inside a neighbour, and one only between two roofs of a height.
            let shown = spans.get(i).into_iter().flatten().filter(|s| {
                !s.parapet_taken && s.hidden_to < parapet_top - 0.05
            });
            for span in shown {
            let (a, c) = (
                poly[i].lerp(poly[(i + 1) % n], span.t0),
                poly[i].lerp(poly[(i + 1) % n], span.t1),
            );
            let u_len = (len * (span.t1 - span.t0) / 4.0) as f32;
            walls.push_quad(
                Vertex { pos: [a.x as f32, roof_y as f32, a.z as f32], normal: n3, uv: [0.0, 0.0] },
                Vertex { pos: [c.x as f32, roof_y as f32, c.z as f32], normal: n3, uv: [u_len, 0.0] },
                Vertex { pos: [c.x as f32, parapet_top as f32, c.z as f32], normal: n3, uv: [u_len, v_top] },
                Vertex { pos: [a.x as f32, parapet_top as f32, a.z as f32], normal: n3, uv: [0.0, v_top] },
            );
            let in_n3 = [-n3[0], 0.0, -n3[2]];
            walls.push_quad(
                Vertex { pos: [c.x as f32, roof_y as f32, c.z as f32], normal: in_n3, uv: [0.0, 0.0] },
                Vertex { pos: [a.x as f32, roof_y as f32, a.z as f32], normal: in_n3, uv: [u_len, 0.0] },
                Vertex { pos: [a.x as f32, parapet_top as f32, a.z as f32], normal: in_n3, uv: [u_len, v_top] },
                Vertex { pos: [c.x as f32, parapet_top as f32, c.z as f32], normal: in_n3, uv: [0.0, v_top] },
            );
            }
        }
    }
    for [i0, i1, i2] in ear_clip_triangulate_xz(poly) {
        let p0 = poly[i0];
        let p1 = poly[i1];
        let p2 = poly[i2];
        roof.push_tri(
            Vertex { pos: [p0.x as f32, roof_y as f32, p0.z as f32], normal: [0.0, 1.0, 0.0], uv: [(p0.x * 0.25) as f32, (p0.z * 0.25) as f32] },
            Vertex { pos: [p1.x as f32, roof_y as f32, p1.z as f32], normal: [0.0, 1.0, 0.0], uv: [(p1.x * 0.25) as f32, (p1.z * 0.25) as f32] },
            Vertex { pos: [p2.x as f32, roof_y as f32, p2.z as f32], normal: [0.0, 1.0, 0.0], uv: [(p2.x * 0.25) as f32, (p2.z * 0.25) as f32] },
        );
    }
}

/// The small things that stand on the flat roofs of the islands and the levant: the stair hut that
/// covers the way up and, beside it, the water tank.
///
/// Ten triangles for the hut (four walls and the slab over them) and a dozen for the tank: cheap
/// enough to put on a third of the roofs of a village, and it is what makes a skyline of azoteas
/// read as a town instead of a plain of white boxes.
fn emit_roof_details(
    poly: &[Point2],
    centroid: Point2,
    roof_y: f64,
    building_id: u64,
    parapet_m: f64,
    walls: &mut MeshData,
    roof: &mut MeshData,
) {
    if poly.len() < 3 {
        return;
    }
    let (u_axis, v_axis, u_min, u_max, v_min, v_max) = footprint_obb(poly);
    let u_span = u_max - u_min;
    let v_span = v_max - v_min;
    if u_span < 5.5 || v_span < 4.5 {
        return;
    }
    let at = |along: f64, across: f64| {
        Point2::new(u_axis.x * along + v_axis.x * across, u_axis.z * along + v_axis.z * across)
    };
    // The hut sits at one end of the roof and the tank at the other, both back from the parapet so
    // they never hang over the street.
    let hut_half_u = 1.2_f64.min(u_span * 0.18);
    let hut_half_v = 1.1_f64.min(v_span * 0.18);
    let hut_h = 2.2 + 0.3 * ((building_id % 3) as f64);
    let hut_along = u_min + hut_half_u + 0.5 + u_span * 0.08;
    let hut_across = v_min + hut_half_v + 0.5 + v_span * 0.06;
    let hut = at(hut_along, hut_across);
    if stands_on_roof(poly, hut, hut_half_u + 0.08, hut_half_v + 0.08) {
        push_roof_hut(hut, hut_half_u, hut_half_v, roof_y, hut_h, walls, roof);
    }

    // Half of the roofs that carry a hut carry a tank too, on the other side of the azotea.
    if building_id % 2 == 0 && u_span >= 7.5 && v_span >= 5.5 {
        let tank = at(
            u_max - 0.9 - u_span * 0.05,
            v_min + v_span * 0.5 + v_span * 0.18,
        );
        let radius = 0.55_f64;
        let height = 0.9 + 0.35 * ((building_id % 4) as f64);
        if stands_on_roof(poly, tank, radius, radius) {
            push_water_tank(tank, radius, roof_y + parapet_m * 0.2, height, roof);
        }
    }
    let _ = centroid;
}

/// Whether a box of these half sizes round `centre` is over the house. The places on a roof are
/// worked out on the rectangle round the footprint, and the empty corner of an L is in the air.
fn stands_on_roof(poly: &[Point2], centre: Point2, half_x: f64, half_z: f64) -> bool {
    let over = |x: f64, z: f64| {
        let mut inside = false;
        for (i, a) in poly.iter().enumerate() {
            let b = poly[(i + 1) % poly.len()];
            if (a.z > z) != (b.z > z) && x < a.x + (z - a.z) / (b.z - a.z) * (b.x - a.x) {
                inside = !inside;
            }
        }
        inside
    };
    [(-1.0, -1.0), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0), (0.0, 0.0)]
        .iter()
        .all(|(sx, sz)| over(centre.x + sx * half_x, centre.z + sz * half_z))
}

/// Four walls and a slab: the stair hut of a flat roof, standing on `roof_y`.
fn push_roof_hut(
    centre: Point2,
    half_u: f64,
    half_v: f64,
    roof_y: f64,
    height: f64,
    walls: &mut MeshData,
    roof: &mut MeshData,
) {
    let corners = [
        Point2::new(centre.x - half_u, centre.z - half_v),
        Point2::new(centre.x + half_u, centre.z - half_v),
        Point2::new(centre.x + half_u, centre.z + half_v),
        Point2::new(centre.x - half_u, centre.z + half_v),
    ];
    let top = roof_y + height;
    for i in 0..4 {
        let a = corners[i];
        let b = corners[(i + 1) % 4];
        let edge = b - a;
        let len = edge.norm().max(1e-6);
        let mut out_n = Point2::new(edge.z / len, -edge.x / len);
        // The winding of the two axes of the footprint is not fixed: the normal is the one that
        // points away from the middle of the hut.
        let mid = a.lerp(b, 0.5);
        if (mid.x - centre.x) * out_n.x + (mid.z - centre.z) * out_n.z < 0.0 {
            out_n = Point2::new(-out_n.x, -out_n.z);
        }
        let n3 = [out_n.x as f32, 0.0, out_n.z as f32];
        walls.push_quad(
            Vertex { pos: [a.x as f32, roof_y as f32, a.z as f32], normal: n3, uv: [0.0, 0.0] },
            Vertex { pos: [b.x as f32, roof_y as f32, b.z as f32], normal: n3, uv: [(len / 3.2) as f32, 0.0] },
            Vertex { pos: [b.x as f32, top as f32, b.z as f32], normal: n3, uv: [(len / 3.2) as f32, (height / 3.2) as f32] },
            Vertex { pos: [a.x as f32, top as f32, a.z as f32], normal: n3, uv: [0.0, (height / 3.2) as f32] },
        );
    }
    // The slab of the hut, a little wider than its walls.
    let cap_u = half_u + 0.08;
    let cap_v = half_v + 0.08;
    let up = [0.0, 1.0, 0.0];
    let cap = [
        Point2::new(centre.x - cap_u, centre.z - cap_v),
        Point2::new(centre.x + cap_u, centre.z - cap_v),
        Point2::new(centre.x + cap_u, centre.z + cap_v),
        Point2::new(centre.x - cap_u, centre.z + cap_v),
    ];
    roof.push_quad(
        Vertex { pos: [cap[0].x as f32, top as f32, cap[0].z as f32], normal: up, uv: [0.0, 0.0] },
        Vertex { pos: [cap[1].x as f32, top as f32, cap[1].z as f32], normal: up, uv: [0.5, 0.0] },
        Vertex { pos: [cap[2].x as f32, top as f32, cap[2].z as f32], normal: up, uv: [0.5, 0.5] },
        Vertex { pos: [cap[3].x as f32, top as f32, cap[3].z as f32], normal: up, uv: [0.0, 0.5] },
    );
}

/// A cylindrical water tank of `segments` sides standing on `base_y`: eight sides and a round top.
fn push_water_tank(centre: Point2, radius: f64, base_y: f64, height: f64, mesh: &mut MeshData) {
    const SEGMENTS: usize = 8;
    let top = base_y + height;
    let ring = |angle: f64| {
        Point2::new(centre.x + radius * angle.cos(), centre.z + radius * angle.sin())
    };
    for segment in 0..SEGMENTS {
        let a0 = segment as f64 / SEGMENTS as f64 * std::f64::consts::TAU;
        let a1 = (segment + 1) as f64 / SEGMENTS as f64 * std::f64::consts::TAU;
        let p0 = ring(a0);
        let p1 = ring(a1);
        let mid = (a0 + a1) * 0.5;
        let n3 = [mid.cos() as f32, 0.0, mid.sin() as f32];
        let u = (segment + 1) as f32 / SEGMENTS as f32;
        mesh.push_quad(
            Vertex { pos: [p0.x as f32, base_y as f32, p0.z as f32], normal: n3, uv: [0.0, 0.0] },
            Vertex { pos: [p1.x as f32, base_y as f32, p1.z as f32], normal: n3, uv: [u, 0.0] },
            Vertex { pos: [p1.x as f32, top as f32, p1.z as f32], normal: n3, uv: [u, (height / 2.0) as f32] },
            Vertex { pos: [p0.x as f32, top as f32, p0.z as f32], normal: n3, uv: [0.0, (height / 2.0) as f32] },
        );
        // The lid, as a fan of triangles on the middle of the tank.
        let hub = [centre.x as f32, top as f32, centre.z as f32];
        mesh.push_tri(
            Vertex { pos: hub, normal: [0.0, 1.0, 0.0], uv: [0.5, 0.5] },
            Vertex { pos: [p0.x as f32, top as f32, p0.z as f32], normal: [0.0, 1.0, 0.0], uv: [0.5 + 0.5 * a0.cos() as f32, 0.5 + 0.5 * a0.sin() as f32] },
            Vertex { pos: [p1.x as f32, top as f32, p1.z as f32], normal: [0.0, 1.0, 0.0], uv: [0.5 + 0.5 * a1.cos() as f32, 0.5 + 0.5 * a1.sin() as f32] },
        );
    }
}

fn push_gable_tri(
    walls: &mut MeshData,
    a: Point2,
    b: Point2,
    eave_y: f64,
    apex: Point3,
    tile_m: f32,
) {
    let edge = b - a;
    let len = edge.norm();
    if len < 1e-4 {
        return;
    }
    let out_n = Point2::new(edge.z / len, -edge.x / len);
    let n3 = [out_n.x as f32, 0.0, out_n.z as f32];
    let p0 = [a.x as f32, eave_y as f32, a.z as f32];
    let p1 = [b.x as f32, eave_y as f32, b.z as f32];
    let p2 = apex.to_f32_array();
    let u_len = (len / tile_m as f64) as f32;
    let v_apex = ((apex.y - eave_y) / 3.2) as f32;
    walls.push_tri(
        Vertex { pos: p0, normal: n3, uv: [0.0, 0.0] },
        Vertex { pos: p1, normal: n3, uv: [u_len, 0.0] },
        Vertex { pos: p2, normal: n3, uv: [u_len * 0.5, v_apex] },
    );
}

fn push_pitched_tri_3d(mesh: &mut MeshData, a: Point3, b: Point3, c: Point3) {
    let p0 = a.to_f32_array();
    let p1 = b.to_f32_array();
    let p2 = c.to_f32_array();
    let n = tri_normal(p0, p1, p2);
    mesh.push_tri(
        Vertex { pos: p0, normal: n, uv: [(a.x * 0.25) as f32, (a.z * 0.25) as f32] },
        Vertex { pos: p1, normal: n, uv: [(b.x * 0.25) as f32, (b.z * 0.25) as f32] },
        Vertex { pos: p2, normal: n, uv: [(c.x * 0.25) as f32, (c.z * 0.25) as f32] },
    );
}

#[allow(clippy::too_many_arguments)]
fn emit_gabled_roof(
    poly: &[Point2],
    roof_y: f64,
    ridge_lift: f64,
    overhang: f64,
    _u_axis: Point2,
    v_axis: Point2,
    v_min: f64,
    v_max: f64,
    walls: &mut MeshData,
    roof: &mut MeshData,
) {
    let apex_y = roof_y + ridge_lift;
    let eave_poly = offset_eaves_outward(poly, overhang);
    if eave_poly.len() == 4 && is_convex_ccw(&eave_poly) {
        let p0 = eave_poly[0];
        let p1 = eave_poly[1];
        let p2 = eave_poly[2];
        let p3 = eave_poly[3];
        let d01 = p0.dist(p1) + p2.dist(p3);
        let d12 = p1.dist(p2) + p3.dist(p0);
        let tile = walls.mesh_material.uv_tile_m();
        if d01 >= d12 {
            let mid_a = p3.lerp(p0, 0.5);
            let mid_b = p1.lerp(p2, 0.5);
            let r0 = Point3::new(mid_a.x, apex_y, mid_a.z);
            let r1 = Point3::new(mid_b.x, apex_y, mid_b.z);
            push_pitched_quad(roof, p0, p1, roof_y, r1, r0);
            push_pitched_quad(roof, p2, p3, roof_y, r0, r1);
            emit_ridge_cap(roof, r0, r1);
            let wm_a = poly[3].lerp(poly[0], 0.5);
            let wm_b = poly[1].lerp(poly[2], 0.5);
            push_gable_tri(walls, poly[3], poly[0], roof_y, Point3::new(wm_a.x, apex_y, wm_a.z), tile);
            push_gable_tri(walls, poly[1], poly[2], roof_y, Point3::new(wm_b.x, apex_y, wm_b.z), tile);
        } else {
            let mid_a = p0.lerp(p1, 0.5);
            let mid_b = p2.lerp(p3, 0.5);
            let r0 = Point3::new(mid_a.x, apex_y, mid_a.z);
            let r1 = Point3::new(mid_b.x, apex_y, mid_b.z);
            push_pitched_quad(roof, p1, p2, roof_y, r1, r0);
            push_pitched_quad(roof, p3, p0, roof_y, r0, r1);
            emit_ridge_cap(roof, r0, r1);
            let wm_a = poly[0].lerp(poly[1], 0.5);
            let wm_b = poly[2].lerp(poly[3], 0.5);
            push_gable_tri(walls, poly[0], poly[1], roof_y, Point3::new(wm_a.x, apex_y, wm_a.z), tile);
            push_gable_tri(walls, poly[2], poly[3], roof_y, Point3::new(wm_b.x, apex_y, wm_b.z), tile);
        }
        return;
    }

    // General polygon: split ear-clipped triangles along the OBB ridge plane v = v_mid.
    let v_mid = 0.5 * (v_min + v_max);
    let half_v = (0.5 * (v_max - v_min) + overhang).max(0.5);
    let ridge_pt = |p: Point2| -> Point3 {
        let dv = (p.dot(v_axis) - v_mid).abs();
        let y = roof_y + ridge_lift * (1.0 - (dv / half_v).clamp(0.0, 1.0));
        Point3::new(p.x, y, p.z)
    };
    for [i0, i1, i2] in ear_clip_triangulate_xz(&eave_poly) {
        let pts = [eave_poly[i0], eave_poly[i1], eave_poly[i2]];
        let d = [
            pts[0].dot(v_axis) - v_mid,
            pts[1].dot(v_axis) - v_mid,
            pts[2].dot(v_axis) - v_mid,
        ];
        let pos = [d[0] >= -1e-6, d[1] >= -1e-6, d[2] >= -1e-6];
        let neg = [d[0] <= 1e-6, d[1] <= 1e-6, d[2] <= 1e-6];
        if pos.iter().all(|&b| b) || neg.iter().all(|&b| b) {
            push_pitched_tri_3d(roof, ridge_pt(pts[0]), ridge_pt(pts[1]), ridge_pt(pts[2]));
        } else {
            // Isolate the lone vertex on one side of the ridge line.
            let pos_count = d.iter().filter(|&&v| v > 0.0).count();
            let lone = if pos_count == 1 {
                d.iter().position(|&v| v > 0.0).unwrap()
            } else {
                d.iter().position(|&v| v <= 0.0).unwrap()
            };
            let b_idx = (lone + 1) % 3;
            let c_idx = (lone + 2) % 3;
            let t_ab = (d[lone] / (d[lone] - d[b_idx])).clamp(0.0, 1.0);
            let t_ac = (d[lone] / (d[lone] - d[c_idx])).clamp(0.0, 1.0);
            let m_ab = pts[lone].lerp(pts[b_idx], t_ab);
            let m_ac = pts[lone].lerp(pts[c_idx], t_ac);
            let p_ab = Point3::new(m_ab.x, apex_y, m_ab.z);
            let p_ac = Point3::new(m_ac.x, apex_y, m_ac.z);
            let va = ridge_pt(pts[lone]);
            let vb = ridge_pt(pts[b_idx]);
            let vc = ridge_pt(pts[c_idx]);
            push_pitched_tri_3d(roof, va, p_ab, p_ac);
            push_pitched_tri_3d(roof, p_ab, vb, vc);
            push_pitched_tri_3d(roof, p_ab, vc, p_ac);
        }
    }

    // Close vertical gable tympanums for wall edges crossing the ridge line.
    let wall_half_v = (0.5 * (v_max - v_min)).max(0.5);
    let wall_y = |p: Point2| -> f64 {
        let dv = (p.dot(v_axis) - v_mid).abs();
        roof_y + ridge_lift * (1.0 - (dv / wall_half_v).clamp(0.0, 1.0))
    };
    let tile = walls.mesh_material.uv_tile_m();
    for i in 0..poly.len() {
        let a = poly[i];
        let c = poly[(i + 1) % poly.len()];
        let da = a.dot(v_axis) - v_mid;
        let dc = c.dot(v_axis) - v_mid;
        if da * dc < -1e-6 {
            let t = (da / (da - dc)).clamp(0.0, 1.0);
            let m = a.lerp(c, t);
            push_gable_tri(walls, a, c, roof_y, Point3::new(m.x, apex_y, m.z), tile);
        } else {
            let ya = wall_y(a);
            let yc = wall_y(c);
            if ya - roof_y > 0.05 || yc - roof_y > 0.05 {
                let edge = c - a;
                let len = edge.norm();
                if len >= 1e-4 {
                    let out_n = Point2::new(edge.z / len, -edge.x / len);
                    let n3 = [out_n.x as f32, 0.0, out_n.z as f32];
                    let u_len = (len / tile as f64) as f32;
                    walls.push_quad(
                        Vertex { pos: [a.x as f32, roof_y as f32, a.z as f32], normal: n3, uv: [0.0, 0.0] },
                        Vertex { pos: [c.x as f32, roof_y as f32, c.z as f32], normal: n3, uv: [u_len, 0.0] },
                        Vertex { pos: [c.x as f32, yc as f32, c.z as f32], normal: n3, uv: [u_len, ((yc - roof_y) / 3.2) as f32] },
                        Vertex { pos: [a.x as f32, ya as f32, a.z as f32], normal: n3, uv: [0.0, ((ya - roof_y) / 3.2) as f32] },
                    );
                }
            }
        }
    }
}

/// The hipped roof of one convex part of a house, at the pitch of the whole house: a narrow wing
/// gets a lower ridge. Closed all round at eave height, so two parts meet in a valley.
fn emit_roof_part(part: &[Point2], roof_y: f64, house_lift: f64, house_span: f64, roof: &mut MeshData) {
    let (.., v_min, v_max) = footprint_obb(part);
    let lift = house_lift * ((v_max - v_min) / house_span).clamp(0.6, 1.0);
    let n = part.len() as f64;
    let sum = part.iter().fold(Point2::new(0.0, 0.0), |a, p| Point2::new(a.x + p.x, a.z + p.z));
    emit_hipped_roof(part, sum.scale(1.0 / n), roof_y, lift, 0.0, roof);
}

fn emit_hipped_roof(
    poly: &[Point2],
    centroid: Point2,
    roof_y: f64,
    ridge_lift: f64,
    overhang: f64,
    roof: &mut MeshData,
) {
    let apex_y = roof_y + ridge_lift;
    let eave_poly = offset_eaves_outward(poly, overhang);
    if eave_poly.len() == 4 && is_convex_ccw(&eave_poly) {
        let p0 = eave_poly[0];
        let p1 = eave_poly[1];
        let p2 = eave_poly[2];
        let p3 = eave_poly[3];
        let d01 = p0.dist(p1) + p2.dist(p3);
        let d12 = p1.dist(p2) + p3.dist(p0);
        if d01 >= d12 {
            let mid_a = p3.lerp(p0, 0.5);
            let mid_b = p1.lerp(p2, 0.5);
            let inset = (0.35 * (d12 * 0.5) / mid_a.dist(mid_b).max(1.0)).clamp(0.12, 0.38);
            let r0 = Point3::new(mid_a.lerp(mid_b, inset).x, apex_y, mid_a.lerp(mid_b, inset).z);
            let r1 = Point3::new(mid_b.lerp(mid_a, inset).x, apex_y, mid_b.lerp(mid_a, inset).z);
            push_pitched_quad(roof, p0, p1, roof_y, r1, r0);
            push_pitched_quad(roof, p2, p3, roof_y, r0, r1);
            push_pitched_tri(roof, p3, p0, roof_y, r0);
            push_pitched_tri(roof, p1, p2, roof_y, r1);
            emit_ridge_cap(roof, r0, r1);
        } else {
            let mid_a = p0.lerp(p1, 0.5);
            let mid_b = p2.lerp(p3, 0.5);
            let inset = (0.35 * (d01 * 0.5) / mid_a.dist(mid_b).max(1.0)).clamp(0.12, 0.38);
            let r0 = Point3::new(mid_a.lerp(mid_b, inset).x, apex_y, mid_a.lerp(mid_b, inset).z);
            let r1 = Point3::new(mid_b.lerp(mid_a, inset).x, apex_y, mid_b.lerp(mid_a, inset).z);
            push_pitched_quad(roof, p1, p2, roof_y, r1, r0);
            push_pitched_quad(roof, p3, p0, roof_y, r0, r1);
            push_pitched_tri(roof, p0, p1, roof_y, r0);
            push_pitched_tri(roof, p2, p3, roof_y, r1);
            emit_ridge_cap(roof, r0, r1);
        }
        return;
    }

    emit_pyramidal_roof(poly, centroid, roof_y, ridge_lift, overhang, roof);
}

fn emit_pyramidal_roof(
    poly: &[Point2],
    centroid: Point2,
    roof_y: f64,
    ridge_lift: f64,
    overhang: f64,
    roof: &mut MeshData,
) {
    let apex_y = roof_y + ridge_lift;
    let eave_poly = offset_eaves_outward(poly, overhang);
    let area_sign = signed_area_xz(&eave_poly).signum();
    let is_star = eave_poly.len() <= 10
        || (0..eave_poly.len()).all(|i| {
            let a = eave_poly[i];
            let c = eave_poly[(i + 1) % eave_poly.len()];
            ((c.x - a.x) * (centroid.z - a.z) - (c.z - a.z) * (centroid.x - a.x)) * area_sign
                > -1e-4
        });
    if is_star {
        let apex = Point3::new(centroid.x, apex_y, centroid.z);
        for i in 0..eave_poly.len() {
            let a = eave_poly[i];
            let c = eave_poly[(i + 1) % eave_poly.len()];
            push_pitched_tri(roof, a, c, roof_y, apex);
        }
    } else {
        for [i0, i1, i2] in ear_clip_triangulate_xz(&eave_poly) {
            let p0 = eave_poly[i0];
            let p1 = eave_poly[i1];
            let p2 = eave_poly[i2];
            roof.push_tri(
                Vertex { pos: [p0.x as f32, roof_y as f32, p0.z as f32], normal: [0.0, 1.0, 0.0], uv: [(p0.x * 0.25) as f32, (p0.z * 0.25) as f32] },
                Vertex { pos: [p1.x as f32, roof_y as f32, p1.z as f32], normal: [0.0, 1.0, 0.0], uv: [(p1.x * 0.25) as f32, (p1.z * 0.25) as f32] },
                Vertex { pos: [p2.x as f32, roof_y as f32, p2.z as f32], normal: [0.0, 1.0, 0.0], uv: [(p2.x * 0.25) as f32, (p2.z * 0.25) as f32] },
            );
        }
    }
}

#[allow(clippy::too_many_arguments)]
fn emit_church_tower(
    centroid: Point2,
    u_axis: Point2,
    v_axis: Point2,
    u_min: f64,
    u_max: f64,
    minor_span: f64,
    ground_y: f64,
    nave_apex_y: f64,
    nave_height: f64,
    walls: &mut MeshData,
    roof: &mut MeshData,
) {
    let side = (minor_span * 0.42).clamp(2.6, 4.4);
    let half = side * 0.5;
    let u_center = centroid.dot(u_axis);
    let end_shift = ((u_max - u_min) * 0.5 - half - 0.6).max(0.0);
    let tower_center = centroid + u_axis.scale(u_center - centroid.dot(u_axis) + end_shift);
    let tower_base_y = (nave_apex_y - 2.0).max(ground_y);
    let tower_top_y = nave_apex_y + (nave_height * 0.48).clamp(3.6, 6.2);

    let corners = [
        tower_center - u_axis.scale(half) - v_axis.scale(half),
        tower_center + u_axis.scale(half) - v_axis.scale(half),
        tower_center + u_axis.scale(half) + v_axis.scale(half),
        tower_center - u_axis.scale(half) + v_axis.scale(half),
    ];
    let mut tower_poly = corners.to_vec();
    if signed_area_xz(&tower_poly) < 0.0 {
        tower_poly.reverse();
    }
    let tile = walls.mesh_material.uv_tile_m();
    let v_h = ((tower_top_y - tower_base_y) / 3.2) as f32;
    for i in 0..4 {
        let a = tower_poly[i];
        let c = tower_poly[(i + 1) % 4];
        let edge = c - a;
        let len = edge.norm();
        let out_n = Point2::new(edge.z / len, -edge.x / len);
        let n3 = [out_n.x as f32, 0.0, out_n.z as f32];
        let u_len = (len / tile as f64) as f32;
        walls.push_quad(
            Vertex { pos: [a.x as f32, tower_base_y as f32, a.z as f32], normal: n3, uv: [0.0, 0.0] },
            Vertex { pos: [c.x as f32, tower_base_y as f32, c.z as f32], normal: n3, uv: [u_len, 0.0] },
            Vertex { pos: [c.x as f32, tower_top_y as f32, c.z as f32], normal: n3, uv: [u_len, v_h] },
            Vertex { pos: [a.x as f32, tower_top_y as f32, a.z as f32], normal: n3, uv: [0.0, v_h] },
        );
    }
    let cap_eaves = offset_eaves_outward(&tower_poly, 0.20);
    let apex = Point3::new(tower_center.x, tower_top_y + 1.6, tower_center.z);
    for i in 0..4 {
        push_pitched_tri(roof, cap_eaves[i], cap_eaves[(i + 1) % 4], tower_top_y, apex);
    }
}

fn push_pitched_tri(mesh: &mut MeshData, a: Point2, b: Point2, eave_y: f64, apex: Point3) {
    let p0 = [a.x as f32, eave_y as f32, a.z as f32];
    let p1 = [b.x as f32, eave_y as f32, b.z as f32];
    let p2 = apex.to_f32_array();
    let n = tri_normal(p0, p1, p2);
    mesh.push_tri(
        Vertex { pos: p0, normal: n, uv: [(a.x * 0.25) as f32, (a.z * 0.25) as f32] },
        Vertex { pos: p1, normal: n, uv: [(b.x * 0.25) as f32, (b.z * 0.25) as f32] },
        Vertex { pos: p2, normal: n, uv: [(apex.x * 0.25) as f32, (apex.z * 0.25) as f32] },
    );
}

/// The underside of the eave overhang: the strip of roof that sticks out past the wall and would
/// otherwise be an open hole when the driver looks up from the street.
///
/// It runs from the wall line out to the eave edge at the height of the roof, facing down.
fn emit_eave_soffit(poly: &[Point2], roof_y: f64, overhang: f64, mesh: &mut MeshData) {
    if overhang <= 0.0 || poly.len() < 3 {
        return;
    }
    let eave = offset_eaves_outward(poly, overhang);
    if eave.len() != poly.len() {
        return;
    }
    let n = poly.len();
    let down = [0.0, -1.0, 0.0];
    for i in 0..n {
        let a = poly[i];
        let b = poly[(i + 1) % n];
        let ea = eave[i];
        let eb = eave[(i + 1) % n];
        let y = roof_y as f32;
        mesh.push_quad(
            Vertex { pos: [a.x as f32, y, a.z as f32], normal: down, uv: [(a.x * 0.25) as f32, (a.z * 0.25) as f32] },
            Vertex { pos: [b.x as f32, y, b.z as f32], normal: down, uv: [(b.x * 0.25) as f32, (b.z * 0.25) as f32] },
            Vertex { pos: [eb.x as f32, y, eb.z as f32], normal: down, uv: [(eb.x * 0.25) as f32, (eb.z * 0.25) as f32] },
            Vertex { pos: [ea.x as f32, y, ea.z as f32], normal: down, uv: [(ea.x * 0.25) as f32, (ea.z * 0.25) as f32] },
        );
    }
}

/// The cap of tiles along the ridge line of a pitched roof.
fn emit_ridge_cap(mesh: &mut MeshData, r0: Point3, r1: Point3) {
    let dx = r1.x - r0.x;
    let dz = r1.z - r0.z;
    let len = (dx * dx + dz * dz).sqrt();
    if len < 0.3 {
        return;
    }
    // Perpendicular of the ridge in plan, and the two slopes of the cap.
    let (px, pz) = (-dz / len, dx / len);
    let drop = 0.09;
    let reach = 0.24;
    for side in [1.0_f64, -1.0] {
        let s0 = Point3::new(r0.x + px * reach * side, r0.y - drop, r0.z + pz * reach * side);
        let s1 = Point3::new(r1.x + px * reach * side, r1.y - drop, r1.z + pz * reach * side);
        let apex0 = Point3::new(r0.x, r0.y + 0.02, r0.z);
        let apex1 = Point3::new(r1.x, r1.y + 0.02, r1.z);
        let p0 = s0.to_f32_array();
        let p1 = s1.to_f32_array();
        let p2 = apex1.to_f32_array();
        let p3 = apex0.to_f32_array();
        let n = tri_normal(p0, p1, p2);
        mesh.push_quad(
            Vertex { pos: p0, normal: n, uv: [(s0.x * 0.25) as f32, (s0.z * 0.25) as f32] },
            Vertex { pos: p1, normal: n, uv: [(s1.x * 0.25) as f32, (s1.z * 0.25) as f32] },
            Vertex { pos: p2, normal: n, uv: [(apex1.x * 0.25) as f32, (apex1.z * 0.25) as f32] },
            Vertex { pos: p3, normal: n, uv: [(apex0.x * 0.25) as f32, (apex0.z * 0.25) as f32] },
        );
    }
}

/// A chimney: the square pot every village roof has, with its cap of tiles.
fn emit_chimney(centre: Point2, base_y: f64, height: f64, mesh: &mut MeshData) {
    let half = 0.28;
    let top = base_y + height;
    let corners = [
        Point2::new(centre.x - half, centre.z - half),
        Point2::new(centre.x + half, centre.z - half),
        Point2::new(centre.x + half, centre.z + half),
        Point2::new(centre.x - half, centre.z + half),
    ];
    for i in 0..4 {
        let a = corners[i];
        let b = corners[(i + 1) % 4];
        let edge = b - a;
        let len = edge.norm().max(1e-6);
        let out_n = Point2::new(edge.z / len, -edge.x / len);
        let n3 = [out_n.x as f32, 0.0, out_n.z as f32];
        let u = (len / 2.4) as f32;
        let v = (height / 2.4) as f32;
        mesh.push_quad(
            Vertex { pos: [a.x as f32, base_y as f32, a.z as f32], normal: n3, uv: [0.0, 0.0] },
            Vertex { pos: [b.x as f32, base_y as f32, b.z as f32], normal: n3, uv: [u, 0.0] },
            Vertex { pos: [b.x as f32, top as f32, b.z as f32], normal: n3, uv: [u, v] },
            Vertex { pos: [a.x as f32, top as f32, a.z as f32], normal: n3, uv: [0.0, v] },
        );
    }
    // The cap: a slab of tiles a little wider than the pot.
    let cap = half + 0.07;
    let up = [0.0, 1.0, 0.0];
    let c = [
        [centre.x - cap, centre.z - cap],
        [centre.x + cap, centre.z - cap],
        [centre.x + cap, centre.z + cap],
        [centre.x - cap, centre.z + cap],
    ];
    mesh.push_quad(
        Vertex { pos: [c[0][0] as f32, (top + 0.06) as f32, c[0][1] as f32], normal: up, uv: [0.0, 0.0] },
        Vertex { pos: [c[1][0] as f32, (top + 0.06) as f32, c[1][1] as f32], normal: up, uv: [0.3, 0.0] },
        Vertex { pos: [c[2][0] as f32, (top + 0.06) as f32, c[2][1] as f32], normal: up, uv: [0.3, 0.3] },
        Vertex { pos: [c[3][0] as f32, (top + 0.06) as f32, c[3][1] as f32], normal: up, uv: [0.0, 0.3] },
    );
}

fn push_pitched_quad(
    mesh: &mut MeshData,
    a: Point2,
    b: Point2,
    eave_y: f64,
    r_b: Point3,
    r_a: Point3,
) {
    let p0 = [a.x as f32, eave_y as f32, a.z as f32];
    let p1 = [b.x as f32, eave_y as f32, b.z as f32];
    let p2 = r_b.to_f32_array();
    let p3 = r_a.to_f32_array();
    let n = tri_normal(p0, p1, p2);
    mesh.push_quad(
        Vertex { pos: p0, normal: n, uv: [(a.x * 0.25) as f32, (a.z * 0.25) as f32] },
        Vertex { pos: p1, normal: n, uv: [(b.x * 0.25) as f32, (b.z * 0.25) as f32] },
        Vertex { pos: p2, normal: n, uv: [(r_b.x * 0.25) as f32, (r_b.z * 0.25) as f32] },
        Vertex { pos: p3, normal: n, uv: [(r_a.x * 0.25) as f32, (r_a.z * 0.25) as f32] },
    );
}

// ---------------------------------------------------------------------------------------------
// Plataformas de cruces agrupados y recorte de calzadas / marcas / arcenes
// ---------------------------------------------------------------------------------------------

const PLATFORM_MOUTH_REACH_M: f64 = 4.5;

struct PlatformSpec {
    group_idx: usize,
    center: Point2,
    hull: Vec<Point2>,
    bbox: [f64; 4],
    y_min: f64,
    y_max: f64,
    boundary_hits: Vec<Vec<(f64, f64, bool)>>,
    material_votes: HashMap<MeshMaterial, f64>,
    emitted_tris: Vec<[Point3; 3]>,
}

fn collect_eligible_surface_junctions(
    graph: &RoadGraph,
    elevations: &ElevationSolution,
    active_edges: Option<&HashSet<usize>>,
) -> HashSet<u64> {
    let mut node_stats: HashMap<u64, (usize, bool, Vec<usize>)> = HashMap::new();
    for edge in &graph.edges {
        if !edge.kind.is_drivable() {
            continue;
        }
        if active_edges.is_some_and(|act| !act.contains(&edge.idx)) {
            continue;
        }
        let is_surface = !edge.tunnel && edge.layer >= 0;
        for nid in [edge.from_node, edge.to_node] {
            let entry = node_stats.entry(nid).or_insert((0, false, Vec::new()));
            entry.0 += 1;
            entry.1 |= is_surface;
            if is_surface && !entry.2.contains(&edge.idx) {
                entry.2.push(edge.idx);
            }
        }
    }
    let mut eligible = HashSet::new();
    for (nid, (deg, any_surface, incident)) in node_stats {
        if deg < 2 || !any_surface {
            continue;
        }
        let mut end_ys = Vec::new();
        for &idx in &incident {
            let Some(pts) = elevations.edge_points.get(idx) else {
                continue;
            };
            let edge = &graph.edges[idx];
            let y = if edge.from_node == nid {
                pts.first().map(|p| p.y)
            } else {
                pts.last().map(|p| p.y)
            };
            if let Some(y) = y {
                end_ys.push(y);
            }
        }
        if let (Some(lo), Some(hi)) = (
            end_ys.iter().copied().reduce(f64::min),
            end_ys.iter().copied().reduce(f64::max),
        ) {
            if hi - lo > 0.35 {
                continue;
            }
        }
        eligible.insert(nid);
    }
    eligible
}

fn push_edge_ribbon_footprint(
    pts: &[Point3],
    half_w: f64,
    hull_pts: &mut Vec<Point2>,
    y_min: &mut f64,
    y_max: &mut f64,
) {
    for i in 0..pts.len() {
        let diff = if i + 1 < pts.len() {
            pts[i + 1].xz() - pts[i].xz()
        } else if i > 0 {
            pts[i].xz() - pts[i - 1].xz()
        } else {
            Point2::new(0.0, 0.0)
        };
        if diff.norm() <= 1e-6 {
            continue;
        }
        let perp = diff.normalized().perp().scale(half_w);
        let p = pts[i].xz();
        hull_pts.push(p + perp);
        hull_pts.push(p - perp);
        *y_min = (*y_min).min(pts[i].y);
        *y_max = (*y_max).max(pts[i].y);
    }
}

fn push_mouth_footprint(
    pts: &[Point3],
    from_start: bool,
    half_w: f64,
    max_reach_m: f64,
    hull_pts: &mut Vec<Point2>,
    y_min: &mut f64,
    y_max: &mut f64,
) {
    if pts.len() < 2 {
        return;
    }
    let ordered: Vec<Point3> = if from_start {
        pts.to_vec()
    } else {
        pts.iter().rev().copied().collect()
    };
    let mut traveled = 0.0_f64;
    for w in ordered.windows(2) {
        let a = w[0];
        let b = w[1];
        let seg_len = a.xz().dist(b.xz());
        if seg_len <= 1e-6 {
            continue;
        }
        let dir = (b.xz() - a.xz()).scale(1.0 / seg_len);
        let perp = dir.perp().scale(half_w);
        hull_pts.push(a.xz() + perp);
        hull_pts.push(a.xz() - perp);
        *y_min = (*y_min).min(a.y);
        *y_max = (*y_max).max(a.y);

        if traveled + seg_len >= max_reach_m {
            let t = ((max_reach_m - traveled) / seg_len).clamp(0.0, 1.0);
            let cut = a.xz().lerp(b.xz(), t);
            let cut_y = a.y + (b.y - a.y) * t;
            hull_pts.push(cut + perp);
            hull_pts.push(cut - perp);
            *y_min = (*y_min).min(cut_y);
            *y_max = (*y_max).max(cut_y);
            return;
        }
        traveled += seg_len;
    }
    if let (Some(&a), Some(&b)) = (ordered.get(ordered.len() - 2), ordered.last()) {
        let diff = b.xz() - a.xz();
        if diff.norm() > 1e-6 {
            let perp = diff.normalized().perp().scale(half_w);
            hull_pts.push(b.xz() + perp);
            hull_pts.push(b.xz() - perp);
        }
    }
}

fn build_junction_platforms(
    graph: &RoadGraph,
    elevations: &ElevationSolution,
    junction_groups: &[JunctionGroup],
    route_samples: &[Sample3D],
    is_corridor_mode: bool,
    main_edges: &HashSet<usize>,
    terrain: &dyn TerrainSampler,
) -> Vec<PlatformSpec> {
    let mut node_max_w: HashMap<u64, f64> = HashMap::new();
    for edge in &graph.edges {
        if !edge.kind.is_drivable() {
            continue;
        }
        let hw = f64::from(edge.width_m) * 0.5;
        for nid in [edge.from_node, edge.to_node] {
            let entry = node_max_w.entry(nid).or_insert(2.0);
            *entry = (*entry).max(hw);
        }
    }

    let mut platforms = Vec::new();
    for (group_idx, group) in junction_groups.iter().enumerate() {
        if group.node_ids.len() < 2 {
            continue;
        }
        let mut hull_pts: Vec<Point2> = Vec::new();
        let mut y_min = f64::INFINITY;
        let mut y_max = f64::NEG_INFINITY;

        for &nid in &group.node_ids {
            let Some(node) = graph.nodes.get(&nid) else {
                continue;
            };
            let ny = elevations
                .node_elevations
                .get(&nid)
                .copied()
                .unwrap_or_else(|| terrain.sample_height(node.pos.x, node.pos.z));
            y_min = y_min.min(ny);
            y_max = y_max.max(ny);
            let r = node_max_w.get(&nid).copied().unwrap_or(2.0).max(2.0);
            for k in 0..8 {
                let ang = k as f64 * std::f64::consts::TAU / 8.0;
                let (s, c) = ang.sin_cos();
                hull_pts.push(Point2::new(node.pos.x + r * c, node.pos.z + r * s));
            }
        }

        for &edge_idx in &group.internal_edges {
            let edge = &graph.edges[edge_idx];
            let hw = f64::from(edge.width_m) * 0.5;
            if is_corridor_mode && main_edges.contains(&edge_idx) {
                let main_pts: Vec<Point3> = route_samples
                    .iter()
                    .filter(|s| s.edge_idx == edge_idx)
                    .map(|s| s.pos)
                    .collect();
                if main_pts.len() >= 2 {
                    push_edge_ribbon_footprint(&main_pts, hw, &mut hull_pts, &mut y_min, &mut y_max);
                }
            }
            if let Some(pts) = elevations.edge_points.get(edge_idx) {
                push_edge_ribbon_footprint(pts, hw, &mut hull_pts, &mut y_min, &mut y_max);
            }
        }

        for &(edge_idx, _nid, is_from) in &group.external_edges {
            let edge = &graph.edges[edge_idx];
            let Some(pts) = elevations.edge_points.get(edge_idx) else {
                continue;
            };
            let len_m: f64 = pts.windows(2).map(|w| w[0].xz().dist(w[1].xz())).sum();
            let reach = (len_m * 0.42).min(PLATFORM_MOUTH_REACH_M);
            if reach < 0.25 {
                continue;
            }
            let hw = f64::from(edge.width_m) * 0.5;
            push_mouth_footprint(pts, is_from, hw, reach, &mut hull_pts, &mut y_min, &mut y_max);
        }

        let hull = convex_hull_ccw_xz(&hull_pts);
        if hull.len() < 3 {
            continue;
        }
        let mut min_x = f64::INFINITY;
        let mut max_x = f64::NEG_INFINITY;
        let mut min_z = f64::INFINITY;
        let mut max_z = f64::NEG_INFINITY;
        for p in &hull {
            min_x = min_x.min(p.x);
            max_x = max_x.max(p.x);
            min_z = min_z.min(p.z);
            max_z = max_z.max(p.z);
        }
        let edge_count = hull.len();
        platforms.push(PlatformSpec {
            group_idx,
            center: group.center,
            hull,
            bbox: [min_x, min_z, max_x, max_z],
            y_min,
            y_max,
            boundary_hits: vec![Vec::new(); edge_count],
            material_votes: HashMap::new(),
            emitted_tris: Vec::new(),
        });
    }
    platforms
}

#[inline]
fn cross_xz(o: Point2, a: Point2, b: Point2) -> f64 {
    (a.x - o.x) * (b.z - o.z) - (a.z - o.z) * (b.x - o.x)
}

fn convex_hull_ccw_xz(pts: &[Point2]) -> Vec<Point2> {
    if pts.len() < 3 {
        return pts.to_vec();
    }
    let mut sorted = pts.to_vec();
    sorted.sort_by(|a, b| a.x.total_cmp(&b.x).then_with(|| a.z.total_cmp(&b.z)));
    sorted.dedup_by(|a, b| a.dist(*b) < 1e-4);
    if sorted.len() < 3 {
        return sorted;
    }
    let mut lower = Vec::with_capacity(sorted.len());
    for &p in &sorted {
        while lower.len() >= 2 && cross_xz(lower[lower.len() - 2], lower[lower.len() - 1], p) <= 1e-6
        {
            lower.pop();
        }
        lower.push(p);
    }
    let mut upper = Vec::with_capacity(sorted.len());
    for &p in sorted.iter().rev() {
        while upper.len() >= 2 && cross_xz(upper[upper.len() - 2], upper[upper.len() - 1], p) <= 1e-6
        {
            upper.pop();
        }
        upper.push(p);
    }
    lower.pop();
    upper.pop();
    lower.extend(upper);
    lower
}

fn point_in_hull(p: Point2, hull: &[Point2], pad_m: f64) -> bool {
    let n = hull.len();
    if n < 3 {
        return false;
    }
    for k in 0..n {
        let a = hull[k];
        let b = hull[(k + 1) % n];
        let len = a.dist(b);
        if len <= 1e-9 {
            continue;
        }
        if cross_xz(a, b, p) / len < -pad_m {
            return false;
        }
    }
    true
}

fn point_in_any_platform(p: Point2, platforms: &[PlatformSpec], pad_m: f64) -> bool {
    for spec in platforms {
        if p.x < spec.bbox[0] - pad_m
            || p.x > spec.bbox[2] + pad_m
            || p.z < spec.bbox[1] - pad_m
            || p.z > spec.bbox[3] + pad_m
        {
            continue;
        }
        if point_in_hull(p, &spec.hull, pad_m) {
            return true;
        }
    }
    false
}

fn hull_outside_distance(p: Point2, hull: &[Point2]) -> f64 {
    if point_in_hull(p, hull, 0.0) {
        return 0.0;
    }
    let n = hull.len();
    let mut best = f64::INFINITY;
    for k in 0..n {
        let a = hull[k];
        let b = hull[(k + 1) % n];
        let d = closest_point_on_segment(p, a, b).0;
        if d < best {
            best = d;
        }
    }
    best
}

fn barycentric_y_in_tri(p: Point2, tri: &[Point3; 3]) -> Option<f64> {
    let a = tri[0].xz();
    let b = tri[1].xz();
    let c = tri[2].xz();
    let denom = cross_xz(a, b, c);
    if denom.abs() <= 1e-9 {
        return None;
    }
    let w0 = cross_xz(b, c, p) / denom;
    let w1 = cross_xz(c, a, p) / denom;
    let w2 = cross_xz(a, b, p) / denom;
    if w0 >= -1e-4 && w1 >= -1e-4 && w2 >= -1e-4 {
        Some(tri[0].y * w0 + tri[1].y * w1 + tri[2].y * w2)
    } else {
        None
    }
}

fn platform_surface_at(
    x: f64,
    z: f64,
    platforms: &[PlatformSpec],
    pad_m: f64,
) -> Option<(f64, f64)> {
    let p = Point2::new(x, z);
    let mut best: Option<(f64, f64)> = None;
    for spec in platforms {
        if spec.emitted_tris.is_empty()
            || x < spec.bbox[0] - pad_m
            || x > spec.bbox[2] + pad_m
            || z < spec.bbox[1] - pad_m
            || z > spec.bbox[3] + pad_m
        {
            continue;
        }
        let dist = hull_outside_distance(p, &spec.hull);
        if dist > pad_m {
            continue;
        }
        let mut y_at = None;
        for tri in &spec.emitted_tris {
            if let Some(y) = barycentric_y_in_tri(p, tri) {
                y_at = Some(y);
                break;
            }
        }
        let y = y_at.unwrap_or_else(|| {
            let mut best_d2 = f64::INFINITY;
            let mut best_y = 0.5 * (spec.y_min + spec.y_max);
            for tri in &spec.emitted_tris {
                for &v in tri {
                    let d2 = v.xz().dist_sq(p);
                    if d2 < best_d2 {
                        best_d2 = d2;
                        best_y = v.y;
                    }
                }
            }
            best_y
        });
        best = match best {
            None => Some((y, dist)),
            Some((_, d0)) if dist < d0 => Some((y, dist)),
            some => some,
        };
    }
    best
}

#[inline]
fn vertex_xz(v: &Vertex) -> Point2 {
    Point2::new(f64::from(v.pos[0]), f64::from(v.pos[2]))
}

fn lerp_vertex(v_in: &Vertex, v_out: &Vertex, t: f64) -> Vertex {
    let t = t.clamp(0.0, 1.0) as f32;
    let pos = [
        v_in.pos[0] + (v_out.pos[0] - v_in.pos[0]) * t,
        v_in.pos[1] + (v_out.pos[1] - v_in.pos[1]) * t,
        v_in.pos[2] + (v_out.pos[2] - v_in.pos[2]) * t,
    ];
    let nx = v_in.normal[0] + (v_out.normal[0] - v_in.normal[0]) * t;
    let ny = v_in.normal[1] + (v_out.normal[1] - v_in.normal[1]) * t;
    let nz = v_in.normal[2] + (v_out.normal[2] - v_in.normal[2]) * t;
    let len = (nx * nx + ny * ny + nz * nz).sqrt();
    let normal = if len > 1e-6 {
        [nx / len, ny / len, nz / len]
    } else {
        v_in.normal
    };
    let uv = [
        v_in.uv[0] + (v_out.uv[0] - v_in.uv[0]) * t,
        v_in.uv[1] + (v_out.uv[1] - v_in.uv[1]) * t,
    ];
    Vertex { pos, normal, uv }
}

fn clip_convex_against_halfplane(
    poly: &[Vertex],
    a: Point2,
    b: Point2,
    edge_len: f64,
    keep_inside: bool,
) -> Vec<Vertex> {
    let n = poly.len();
    if n < 3 {
        return Vec::new();
    }
    let sign = if keep_inside { 1.0 } else { -1.0 };
    let mut out = Vec::with_capacity(n + 2);
    for i in 0..n {
        let va = &poly[i];
        let vb = &poly[(i + 1) % n];
        let da_raw = cross_xz(a, b, vertex_xz(va)) / edge_len;
        let db_raw = cross_xz(a, b, vertex_xz(vb)) / edge_len;
        let sa = da_raw * sign;
        let sb = db_raw * sign;
        let in_a = sa >= -1e-6;
        let in_b = sb >= -1e-6;
        match (in_a, in_b) {
            (true, true) => out.push(*vb),
            (true, false) => {
                // Always interpolate from positive raw side to negative raw side so both sides
                // compute identical boundary coordinates.
                let hit = if da_raw >= db_raw {
                    lerp_vertex(va, vb, da_raw / (da_raw - db_raw))
                } else {
                    lerp_vertex(vb, va, db_raw / (db_raw - da_raw))
                };
                out.push(hit);
            }
            (false, true) => {
                let hit = if da_raw >= db_raw {
                    lerp_vertex(va, vb, da_raw / (da_raw - db_raw))
                } else {
                    lerp_vertex(vb, va, db_raw / (db_raw - da_raw))
                };
                out.push(hit);
                out.push(*vb);
            }
            (false, false) => {}
        }
    }
    out
}

fn poly_area_xz_verts(poly: &[Vertex]) -> f64 {
    if poly.len() < 3 {
        return 0.0;
    }
    let mut sum = 0.0;
    for i in 0..poly.len() {
        let a = vertex_xz(&poly[i]);
        let b = vertex_xz(&poly[(i + 1) % poly.len()]);
        sum += a.x * b.z - b.x * a.z;
    }
    0.5 * sum.abs()
}

fn subtract_hull_from_poly(
    poly: &[Vertex],
    spec: &mut PlatformSpec,
    record_hits: bool,
    is_main: bool,
    material: MeshMaterial,
    out_polys: &mut Vec<Vec<Vertex>>,
) {
    let mut p_min_x = f64::INFINITY;
    let mut p_max_x = f64::NEG_INFINITY;
    let mut p_min_z = f64::INFINITY;
    let mut p_max_z = f64::NEG_INFINITY;
    let mut p_min_y = f64::INFINITY;
    let mut p_max_y = f64::NEG_INFINITY;
    for v in poly {
        let p = vertex_xz(v);
        p_min_x = p_min_x.min(p.x);
        p_max_x = p_max_x.max(p.x);
        p_min_z = p_min_z.min(p.z);
        p_max_z = p_max_z.max(p.z);
        let y = f64::from(v.pos[1]);
        p_min_y = p_min_y.min(y);
        p_max_y = p_max_y.max(y);
    }
    if p_max_x < spec.bbox[0] - 0.05
        || p_min_x > spec.bbox[2] + 0.05
        || p_max_z < spec.bbox[1] - 0.05
        || p_min_z > spec.bbox[3] + 0.05
        || p_max_y < spec.y_min - 0.55
        || p_min_y > spec.y_max + 0.55
    {
        out_polys.push(poly.to_vec());
        return;
    }

    let mut rem = poly.to_vec();
    let m = spec.hull.len();
    for k in 0..m {
        let a = spec.hull[k];
        let b = spec.hull[(k + 1) % m];
        let edge_len = a.dist(b);
        if edge_len <= 1e-9 {
            continue;
        }
        let mut all_out = true;
        let mut all_in = true;
        for v in &rem {
            let d = cross_xz(a, b, vertex_xz(v)) / edge_len;
            if d > 1e-5 {
                all_out = false;
            }
            if d < -1e-5 {
                all_in = false;
            }
        }
        if all_out {
            out_polys.push(rem);
            return;
        }
        if all_in {
            continue;
        }
        let outside_k = clip_convex_against_halfplane(&rem, a, b, edge_len, false);
        if outside_k.len() >= 3 && poly_area_xz_verts(&outside_k) > 1e-7 {
            out_polys.push(outside_k);
        }
        rem = clip_convex_against_halfplane(&rem, a, b, edge_len, true);
        if rem.len() < 3 {
            return;
        }
    }

    if record_hits && rem.len() >= 3 {
        let area = poly_area_xz_verts(&rem);
        if area > 1e-7 {
            let weight = area * if is_main { 4.0 } else { 1.0 };
            *spec.material_votes.entry(material).or_insert(0.0) += weight;
            for v in &rem {
                let p = vertex_xz(v);
                let y = f64::from(v.pos[1]);
                for k in 0..m {
                    let a = spec.hull[k];
                    let b = spec.hull[(k + 1) % m];
                    let (dist, t, _) = closest_point_on_segment(p, a, b);
                    if dist <= 1e-3 {
                        spec.boundary_hits[k].push((t, y, is_main));
                    }
                }
            }
        }
    }
}

fn clip_tri_outside_platforms(
    tri: [Vertex; 3],
    platforms: &mut [PlatformSpec],
    record_hits: bool,
    is_main: bool,
    material: MeshMaterial,
    out_tris: &mut Vec<[Vertex; 3]>,
) {
    let mut polys = vec![tri.to_vec()];
    for spec in platforms.iter_mut() {
        let mut next_polys = Vec::with_capacity(polys.len());
        for poly in polys {
            subtract_hull_from_poly(
                &poly,
                spec,
                record_hits,
                is_main,
                material,
                &mut next_polys,
            );
        }
        polys = next_polys;
        if polys.is_empty() {
            return;
        }
    }
    for poly in polys {
        if poly.len() < 3 {
            continue;
        }
        for i in 1..poly.len() - 1 {
            out_tris.push([poly[0], poly[i], poly[i + 1]]);
        }
    }
}

#[allow(clippy::too_many_arguments)]
fn push_road_quad_clipped(
    mesh: &mut MeshData,
    v0: Vertex,
    v1: Vertex,
    v2: Vertex,
    v3: Vertex,
    clip: bool,
    is_main: bool,
    material: MeshMaterial,
    platforms: &mut [PlatformSpec],
) {
    if !clip || platforms.is_empty() {
        mesh.push_quad(v0, v1, v2, v3);
        return;
    }
    let normal = add_normals(add_normals(v0.normal, v1.normal), add_normals(v2.normal, v3.normal));
    let (v1, v2, v3) = if faces_towards_normal(v0.pos, v1.pos, v2.pos, normal) {
        (v1, v2, v3)
    } else {
        (v3, v2, v1)
    };
    let mut out = Vec::with_capacity(4);
    clip_tri_outside_platforms([v0, v1, v2], platforms, true, is_main, material, &mut out);
    clip_tri_outside_platforms([v0, v2, v3], platforms, true, is_main, material, &mut out);
    for t in out {
        mesh.push_tri(t[0], t[1], t[2]);
    }
}

fn push_quad_clipped_outside(
    mesh: &mut MeshData,
    v0: Vertex,
    v1: Vertex,
    v2: Vertex,
    v3: Vertex,
    platforms: &[PlatformSpec],
) {
    if platforms.is_empty() {
        mesh.push_quad(v0, v1, v2, v3);
        return;
    }
    // Check if any vertex or midpoint is close to any platform bbox before full clipping.
    let mut min_x = f64::INFINITY;
    let mut max_x = f64::NEG_INFINITY;
    let mut min_z = f64::INFINITY;
    let mut max_z = f64::NEG_INFINITY;
    for v in [&v0, &v1, &v2, &v3] {
        min_x = min_x.min(f64::from(v.pos[0]));
        max_x = max_x.max(f64::from(v.pos[0]));
        min_z = min_z.min(f64::from(v.pos[2]));
        max_z = max_z.max(f64::from(v.pos[2]));
    }
    let overlaps = platforms.iter().any(|s| {
        max_x >= s.bbox[0] - 0.1
            && min_x <= s.bbox[2] + 0.1
            && max_z >= s.bbox[1] - 0.1
            && min_z <= s.bbox[3] + 0.1
    });
    if !overlaps {
        mesh.push_quad(v0, v1, v2, v3);
        return;
    }
    let normal = add_normals(add_normals(v0.normal, v1.normal), add_normals(v2.normal, v3.normal));
    let (v1, v2, v3) = if faces_towards_normal(v0.pos, v1.pos, v2.pos, normal) {
        (v1, v2, v3)
    } else {
        (v3, v2, v1)
    };
    let mut out = Vec::with_capacity(4);
    for tri in [[v0, v1, v2], [v0, v2, v3]] {
        let mut polys = vec![tri.to_vec()];
        for spec in platforms {
            let mut next_polys = Vec::with_capacity(polys.len());
            let mut spec_tmp = PlatformSpec {
                group_idx: spec.group_idx,
                center: spec.center,
                hull: spec.hull.clone(),
                bbox: spec.bbox,
                y_min: spec.y_min,
                y_max: spec.y_max,
                boundary_hits: Vec::new(),
                material_votes: HashMap::new(),
                emitted_tris: Vec::new(),
            };
            for poly in polys {
                subtract_hull_from_poly(
                    &poly,
                    &mut spec_tmp,
                    false,
                    false,
                    MeshMaterial::Asphalt,
                    &mut next_polys,
                );
            }
            polys = next_polys;
            if polys.is_empty() {
                break;
            }
        }
        for poly in polys {
            if poly.len() >= 3 {
                for i in 1..poly.len() - 1 {
                    out.push([poly[0], poly[i], poly[i + 1]]);
                }
            }
        }
    }
    for t in out {
        mesh.push_tri(t[0], t[1], t[2]);
    }
}

fn clip_mesh_outside_platforms(mesh: &mut MeshData, platforms: &[PlatformSpec]) {
    if platforms.is_empty() || mesh.indices.is_empty() {
        return;
    }
    let old_verts = std::mem::take(&mut mesh.vertices);
    let old_idx = std::mem::take(&mut mesh.indices);
    // Lightweight read-only wrappers around platform hulls so we never allocate boundary hits.
    let mut scratch: Vec<PlatformSpec> = platforms
        .iter()
        .map(|s| PlatformSpec {
            group_idx: s.group_idx,
            center: s.center,
            hull: s.hull.clone(),
            bbox: s.bbox,
            y_min: s.y_min,
            y_max: s.y_max,
            boundary_hits: Vec::new(),
            material_votes: HashMap::new(),
            emitted_tris: Vec::new(),
        })
        .collect();
    let mut out_tris = Vec::with_capacity(old_idx.len() / 3);
    for tri in old_idx.as_chunks::<3>().0 {
        let v0 = old_verts[tri[0] as usize];
        let v1 = old_verts[tri[1] as usize];
        let v2 = old_verts[tri[2] as usize];
        out_tris.clear();
        clip_tri_outside_platforms(
            [v0, v1, v2],
            &mut scratch,
            false,
            false,
            MeshMaterial::Asphalt,
            &mut out_tris,
        );
        for t in &out_tris {
            mesh.push_tri(t[0], t[1], t[2]);
        }
    }
}

fn pick_boundary_y(hits: &[(f64, bool)]) -> Option<f64> {
    if hits.is_empty() {
        return None;
    }
    let any_main = hits.iter().any(|h| h.1);
    let mut sum = 0.0;
    let mut count = 0usize;
    for &(y, is_main) in hits {
        if !any_main || is_main {
            sum += y;
            count += 1;
        }
    }
    if count > 0 { Some(sum / count as f64) } else { None }
}

fn build_platform_boundary_ring(
    spec: &PlatformSpec,
    route_samples: &[Sample3D],
    road_grid: &RoadSpatialGrid<'_>,
    is_corridor_mode: bool,
    terrain: &dyn TerrainSampler,
) -> Vec<(Point2, f64)> {
    let m = spec.hull.len();
    let edge_lens: Vec<f64> = (0..m)
        .map(|k| spec.hull[k].dist(spec.hull[(k + 1) % m]))
        .collect();

    // Merge corner hits lying near vertex k (end of edge k-1 and start of edge k).
    let mut corner_ys: Vec<Option<f64>> = vec![None; m];
    for k in 0..m {
        let prev = (k + m - 1) % m;
        let prev_len = edge_lens[prev].max(1e-6);
        let curr_len = edge_lens[k].max(1e-6);
        let mut hits: Vec<(f64, bool)> = Vec::new();
        for &(t, y, is_main) in &spec.boundary_hits[prev] {
            if (1.0 - t) * prev_len <= 0.06 {
                hits.push((y, is_main));
            }
        }
        for &(t, y, is_main) in &spec.boundary_hits[k] {
            if t * curr_len <= 0.06 {
                hits.push((y, is_main));
            }
        }
        corner_ys[k] = pick_boundary_y(&hits);
    }

    let mut ring: Vec<(Point2, Option<f64>)> = Vec::new();
    for k in 0..m {
        let a = spec.hull[k];
        let b = spec.hull[(k + 1) % m];
        let len = edge_lens[k];
        if len <= 1e-6 {
            continue;
        }
        ring.push((a, corner_ys[k]));

        let mut interior_hits: Vec<(f64, f64, bool)> = spec.boundary_hits[k]
            .iter()
            .copied()
            .filter(|&(t, _, _)| t * len > 0.06 && (1.0 - t) * len > 0.06)
            .collect();
        interior_hits.sort_by(|x, y| x.0.total_cmp(&y.0));

        // Deduplicate hits within 0.06 m along edge k.
        let mut merged: Vec<(f64, f64)> = Vec::new();
        let mut i = 0;
        while i < interior_hits.len() {
            let t0 = interior_hits[i].0;
            let mut cluster = vec![(interior_hits[i].1, interior_hits[i].2)];
            let mut j = i + 1;
            while j < interior_hits.len() && (interior_hits[j].0 - t0) * len <= 0.06 {
                cluster.push((interior_hits[j].1, interior_hits[j].2));
                j += 1;
            }
            if let Some(y) = pick_boundary_y(&cluster) {
                let t_mid = 0.5 * (t0 + interior_hits[j - 1].0);
                merged.push((t_mid, y));
            }
            i = j;
        }

        // Insert merged hits and subdivide overly long (> 4.0 m) un-hit spans.
        let mut prev_t = 0.0_f64;
        for (t, y) in merged {
            let span_m = (t - prev_t) * len;
            if span_m > 4.0 {
                let steps = (span_m / 3.5).ceil() as usize;
                for s in 1..steps {
                    let ts = prev_t + (t - prev_t) * (s as f64 / steps as f64);
                    ring.push((a.lerp(b, ts), None));
                }
            }
            ring.push((a.lerp(b, t), Some(y)));
            prev_t = t;
        }
        let tail_m = (1.0 - prev_t) * len;
        if tail_m > 4.0 {
            let steps = (tail_m / 3.5).ceil() as usize;
            for s in 1..steps {
                let ts = prev_t + (1.0 - prev_t) * (s as f64 / steps as f64);
                ring.push((a.lerp(b, ts), None));
            }
        }
    }

    let n = ring.len();
    if n == 0 {
        return Vec::new();
    }
    let pinned_indices: Vec<usize> = (0..n).filter(|&i| ring[i].1.is_some()).collect();
    if pinned_indices.is_empty() {
        return ring
            .into_iter()
            .map(|(p, _)| {
                let y = sample_platform_fallback_y(p, route_samples, road_grid, is_corridor_mode, terrain);
                (p, y)
            })
            .collect();
    }

    // Arc-length linear interpolation around the closed ring for un-pinned corners/chords.
    let mut cum_s = vec![0.0_f64; n + 1];
    for i in 0..n {
        cum_s[i + 1] = cum_s[i] + ring[i].0.dist(ring[(i + 1) % n].0);
    }
    let perimeter = cum_s[n].max(1e-6);

    let mut out: Vec<(Point2, f64)> = ring.iter().map(|&(p, y)| (p, y.unwrap_or(0.0))).collect();
    for p_idx in 0..pinned_indices.len() {
        let i0 = pinned_indices[p_idx];
        let i1 = pinned_indices[(p_idx + 1) % pinned_indices.len()];
        let y0 = out[i0].1;
        let y1 = out[i1].1;
        let span = if i1 > i0 {
            cum_s[i1] - cum_s[i0]
        } else {
            (perimeter - cum_s[i0]) + cum_s[i1]
        };
        let mut cur = (i0 + 1) % n;
        while cur != i1 {
            let d = if cur > i0 {
                cum_s[cur] - cum_s[i0]
            } else {
                (perimeter - cum_s[i0]) + cum_s[cur]
            };
            let t = if span > 1e-6 { (d / span).clamp(0.0, 1.0) } else { 0.0 };
            out[cur].1 = y0 + (y1 - y0) * t;
            cur = (cur + 1) % n;
        }
    }
    out
}

fn sample_platform_fallback_y(
    p: Point2,
    route_samples: &[Sample3D],
    road_grid: &RoadSpatialGrid<'_>,
    is_corridor_mode: bool,
    terrain: &dyn TerrainSampler,
) -> f64 {
    if is_corridor_mode {
        if let Some(y) = main_road_surface_at(p.x, p.z, road_grid) {
            return y;
        }
        if let Some(s) = route_samples
            .iter()
            .min_by(|a, b| a.pos.xz().dist(p).total_cmp(&b.pos.xz().dist(p)))
        {
            if s.pos.xz().dist(p) <= 15.0 {
                return s.pos.y;
            }
        }
    }
    if let Some((y, _, _)) = surface_road_at(p.x, p.z, road_grid) {
        return y;
    }
    terrain.sample_height(p.x, p.z)
}

fn main_road_surface_at(x: f64, z: f64, grid: &RoadSpatialGrid<'_>) -> Option<f64> {
    let p = Point2::new(x, z);
    let mut best: Option<(f64, f64)> = None;
    for &seg_idx in grid.candidates_at(x, z) {
        let seg = &grid.segments[seg_idx as usize];
        if !seg.is_main {
            continue;
        }
        let (d, t, _) = closest_point_on_segment(p, seg.a.xz(), seg.b.xz());
        if d > seg.half_width + 0.05 {
            continue;
        }
        let center = seg.a.xz().lerp(seg.b.xz(), t);
        let dir = seg.dir;
        let lat = p.sub(center).dot(dir.perp());
        let y = seg.a.y + (seg.b.y - seg.a.y) * t
            + carriageway_offset(seg.bank_rad, seg.oneway, lat);
        if best.is_none_or(|(_, bd)| d < bd) {
            best = Some((y, d));
        }
    }
    best.map(|(y, _)| y)
}

fn min_hull_edge_dist(p: Point2, hull: &[Point2]) -> f64 {
    let n = hull.len();
    let mut min_d = f64::INFINITY;
    for k in 0..n {
        let d = closest_point_on_segment(p, hull[k], hull[(k + 1) % n]).0;
        min_d = min_d.min(d);
    }
    min_d
}

fn in_circumcircle(a: Point2, b: Point2, c: Point2, p: Point2) -> bool {
    let ax = a.x - p.x;
    let az = a.z - p.z;
    let bx = b.x - p.x;
    let bz = b.z - p.z;
    let cx = c.x - p.x;
    let cz = c.z - p.z;
    let det_orient = (b.x - a.x) * (c.z - a.z) - (b.z - a.z) * (c.x - a.x);
    let det = (ax * ax + az * az) * (bx * cz - cx * bz)
        - (bx * bx + bz * bz) * (ax * cz - cx * az)
        + (cx * cx + cz * cz) * (ax * bz - bx * az);
    if det_orient >= 0.0 {
        det > 1e-9
    } else {
        det < -1e-9
    }
}

fn bowyer_watson_delaunay_2d(pts: &[Point2]) -> Vec<[usize; 3]> {
    let n = pts.len();
    if n < 3 {
        return Vec::new();
    }
    let mut cx = 0.0;
    let mut cz = 0.0;
    for p in pts {
        cx += p.x;
        cz += p.z;
    }
    cx /= n as f64;
    cz /= n as f64;

    let mut local: Vec<Point2> = pts.iter().map(|p| Point2::new(p.x - cx, p.z - cz)).collect();
    let max_r = local
        .iter()
        .map(|p| p.x.abs().max(p.z.abs()))
        .reduce(f64::max)
        .unwrap_or(10.0)
        .max(1.0);
    let span = max_r * 20.0 + 100.0;
    let s0 = n;
    let s1 = n + 1;
    let s2 = n + 2;
    local.push(Point2::new(-span, -span));
    local.push(Point2::new(2.0 * span, -span));
    local.push(Point2::new(0.0, 2.0 * span));

    let mut tris: Vec<[usize; 3]> = vec![[s0, s1, s2]];
    for i in 0..n {
        let p = local[i];
        let mut bad = Vec::new();
        let mut kept = Vec::with_capacity(tris.len());
        for &tri in &tris {
            if in_circumcircle(local[tri[0]], local[tri[1]], local[tri[2]], p) {
                bad.push(tri);
            } else {
                kept.push(tri);
            }
        }
        // Directed boundary edges of the polygonal hole appear exactly once across `bad`.
        let mut edges: Vec<[usize; 2]> = Vec::with_capacity(bad.len() * 3);
        for t in &bad {
            edges.push([t[0], t[1]]);
            edges.push([t[1], t[2]]);
            edges.push([t[2], t[0]]);
        }
        let mut hole_edges: Vec<[usize; 2]> = Vec::new();
        for (ei, &e) in edges.iter().enumerate() {
            let shared = edges
                .iter()
                .enumerate()
                .any(|(ej, &other)| ei != ej && other[0] == e[1] && other[1] == e[0]);
            if !shared {
                hole_edges.push(e);
            }
        }
        for e in hole_edges {
            kept.push([e[0], e[1], i]);
        }
        tris = kept;
    }

    tris.into_iter()
        .filter(|t| t[0] < n && t[1] < n && t[2] < n)
        .collect()
}

fn build_platform_mesh(
    spec: &mut PlatformSpec,
    route_samples: &[Sample3D],
    road_grid: &RoadSpatialGrid<'_>,
    is_corridor_mode: bool,
    terrain: &dyn TerrainSampler,
) -> Option<MeshData> {
    let ring = build_platform_boundary_ring(spec, route_samples, road_grid, is_corridor_mode, terrain);
    if ring.len() < 3 {
        return None;
    }

    let mut all_pts: Vec<Point2> = ring.iter().map(|&(p, _)| p).collect();
    let mut ys: Vec<f64> = ring.iter().map(|&(_, y)| y).collect();
    let mut pinned: Vec<bool> = vec![true; ring.len()];

    let too_close = |p: Point2, pts: &[Point2], min_d: f64| -> bool {
        let min_d2 = min_d * min_d;
        pts.iter().any(|q| q.dist_sq(p) < min_d2)
    };

    // Anchor interior along the smoothed main carriageway centerline first so crown/crest stays true.
    if is_corridor_mode {
        for s in route_samples {
            let p = s.pos.xz();
            if p.x < spec.bbox[0]
                || p.x > spec.bbox[2]
                || p.z < spec.bbox[1]
                || p.z > spec.bbox[3]
            {
                continue;
            }
            if point_in_hull(p, &spec.hull, 0.0)
                && min_hull_edge_dist(p, &spec.hull) >= 0.45
                && !too_close(p, &all_pts, 0.9)
            {
                all_pts.push(p);
                ys.push(s.pos.y);
                pinned.push(true);
            }
        }
    }

    // Add a regular 2.0 m interior grid; points on `main` (or surface roads in FreeRoam) pin
    // directly to the carriageway cross-section, others relax smoothly via Laplacian passes.
    const GRID_STEP_M: f64 = 2.0;
    let nx = ((spec.bbox[2] - spec.bbox[0]) / GRID_STEP_M).ceil() as usize;
    let nz = ((spec.bbox[3] - spec.bbox[1]) / GRID_STEP_M).ceil() as usize;
    for iz in 1..nz {
        let z = spec.bbox[1] + iz as f64 * GRID_STEP_M;
        for ix in 1..nx {
            let x = spec.bbox[0] + ix as f64 * GRID_STEP_M;
            let p = Point2::new(x, z);
            if !point_in_hull(p, &spec.hull, 0.0)
                || min_hull_edge_dist(p, &spec.hull) < 0.45
                || too_close(p, &all_pts, 0.55)
            {
                continue;
            }
            let pinned_y = if is_corridor_mode {
                main_road_surface_at(x, z, road_grid)
            } else {
                surface_road_at(x, z, road_grid)
                    .and_then(|(y, d, hw)| if d <= hw + 0.05 { Some(y) } else { None })
            };
            all_pts.push(p);
            ys.push(pinned_y.unwrap_or(0.0));
            pinned.push(pinned_y.is_some());
        }
    }

    // Initialize unpinned interior points with inverse-distance-squared weighting from pinned ones.
    let pinned_idxs: Vec<usize> = (0..all_pts.len()).filter(|&i| pinned[i]).collect();
    for i in 0..all_pts.len() {
        if pinned[i] {
            continue;
        }
        let mut w_sum = 0.0;
        let mut y_sum = 0.0;
        for &j in &pinned_idxs {
            let d2 = all_pts[i].dist_sq(all_pts[j]) + 1e-4;
            let w = 1.0 / d2;
            w_sum += w;
            y_sum += w * ys[j];
        }
        ys[i] = if w_sum > 0.0 {
            y_sum / w_sum
        } else {
            0.5 * (spec.y_min + spec.y_max)
        };
    }

    let raw_tris = bowyer_watson_delaunay_2d(&all_pts);
    let kept_tris: Vec<[usize; 3]> = raw_tris
        .into_iter()
        .filter(|&[i0, i1, i2]| {
            let area = 0.5 * cross_xz(all_pts[i0], all_pts[i1], all_pts[i2]).abs();
            if area <= 1e-5 {
                return false;
            }
            let centroid = Point2::new(
                (all_pts[i0].x + all_pts[i1].x + all_pts[i2].x) / 3.0,
                (all_pts[i0].z + all_pts[i1].z + all_pts[i2].z) / 3.0,
            );
            point_in_hull(centroid, &spec.hull, 1e-3)
        })
        .collect();
    if kept_tris.is_empty() {
        return None;
    }

    // Smooth unpinned interior vertices with 40 Gauss-Seidel Laplacian passes.
    let v_count = all_pts.len();
    let mut adj: Vec<Vec<usize>> = vec![Vec::new(); v_count];
    for &[i0, i1, i2] in &kept_tris {
        for (a, b) in [(i0, i1), (i1, i2), (i2, i0)] {
            if !adj[a].contains(&b) {
                adj[a].push(b);
            }
            if !adj[b].contains(&a) {
                adj[b].push(a);
            }
        }
    }
    for _ in 0..40 {
        for i in 0..v_count {
            if pinned[i] || adj[i].is_empty() {
                continue;
            }
            let sum: f64 = adj[i].iter().map(|&nb| ys[nb]).sum();
            ys[i] = sum / adj[i].len() as f64;
        }
    }

    let material = spec
        .material_votes
        .iter()
        .max_by(|a, b| a.1.total_cmp(b.1))
        .map(|(&m, _)| m)
        .unwrap_or(MeshMaterial::Asphalt);
    let mat_tag = match material {
        MeshMaterial::Dirt => "dirt",
        MeshMaterial::Gravel => "gravel",
        MeshMaterial::Setts => "cobblestone",
        _ => "asphalt",
    };
    let uv_tile = material.uv_tile_m();

    // Orient triangles consistently upwards (+Y normal) and accumulate smooth vertex normals.
    let pts3: Vec<Point3> = (0..v_count)
        .map(|i| Point3::new(all_pts[i].x, ys[i], all_pts[i].z))
        .collect();
    let mut oriented_tris: Vec<[usize; 3]> = Vec::with_capacity(kept_tris.len());
    let mut norm_accum = vec![[0.0_f32; 3]; v_count];
    spec.emitted_tris.clear();

    for &[i0, i1, i2] in &kept_tris {
        let p0 = pts3[i0].to_f32_array();
        let p1 = pts3[i1].to_f32_array();
        let p2 = pts3[i2].to_f32_array();
        let tri = if faces_towards_normal(p0, p1, p2, [0.0, 1.0, 0.0]) {
            [i0, i1, i2]
        } else {
            [i0, i2, i1]
        };
        let fn_vec = tri_normal(
            pts3[tri[0]].to_f32_array(),
            pts3[tri[1]].to_f32_array(),
            pts3[tri[2]].to_f32_array(),
        );
        for &vi in &tri {
            norm_accum[vi][0] += fn_vec[0];
            norm_accum[vi][1] += fn_vec[1];
            norm_accum[vi][2] += fn_vec[2];
        }
        oriented_tris.push(tri);
        spec.emitted_tris
            .push([pts3[tri[0]], pts3[tri[1]], pts3[tri[2]]]);
    }

    let mut mesh = MeshData::new(
        format!("1ROAD_junction_group_{}", spec.group_idx),
        mat_tag,
        SurfaceKind::Road,
        material,
        true,
    );
    mesh.vertices.reserve(v_count);
    for i in 0..v_count {
        let n = norm_accum[i];
        let len = (n[0] * n[0] + n[1] * n[1] + n[2] * n[2]).sqrt();
        let normal = if len > 1e-6 && n[1] >= 0.0 {
            [n[0] / len, n[1] / len, n[2] / len]
        } else {
            [0.0, 1.0, 0.0]
        };
        mesh.vertices.push(Vertex {
            pos: pts3[i].to_f32_array(),
            normal,
            uv: [pts3[i].x as f32 / uv_tile, pts3[i].z as f32 / uv_tile],
        });
    }
    mesh.indices.reserve(oriented_tris.len() * 3);
    for tri in oriented_tris {
        mesh.indices.push(tri[0] as u32);
        mesh.indices.push(tri[1] as u32);
        mesh.indices.push(tri[2] as u32);
    }

    Some(mesh)
}

/// Non-carriageway surface detected above a route carriageway across its width.
#[derive(Debug, Clone, PartialEq)]
pub struct CarriagewayOverlay {
    pub mesh_name: String,
    pub max_excess_m: f32,
    pub sample_count: usize,
}

impl MeshGenerator {
    /// Ensures no non-carriageway surface, verge, shoulder, sidewalk, terrain triangle, or
    /// at-grade branch patch remains above the route's main carriageway across its width.
    fn clear_route_carriageway_overlays(
        route_samples: &[Sample3D],
        chunk_map: &mut BTreeMap<(i32, i32), Vec<MeshData>>,
    ) {
        if route_samples.len() < 2 {
            return;
        }
        let mut route_segs = Vec::with_capacity(route_samples.len() - 1);
        let mut is_tunnel_seg = Vec::with_capacity(route_samples.len() - 1);
        for w in route_samples.windows(2) {
            let (a, b) = (w[0].pos, w[1].pos);
            route_segs.push(SurfaceRoadSegment {
                a,
                b,
                half_width: w[0].width_m.max(w[1].width_m) as f64 * 0.5,
                edge_idx: w[0].edge_idx,
                bank_rad: 0.5 * (w[0].bank_rad + w[1].bank_rad),
                oneway: w[0].oneway,
                urban: w[0].kind.is_urban(),
                class: road_class(w[0].kind),
                priority: give_way_rank(w[0].kind),
                is_main: true,
                is_asphalt: w[0].surface == RoadSurfaceType::Asphalt,
                dir: b.xz().sub(a.xz()).normalized(),
            });
            is_tunnel_seg.push(w[0].is_tunnel || w[1].is_tunnel);
        }
        let route_grid = RoadSpatialGrid::new(&route_segs, 12.0, 2.0);

        // Cada malla se recorta contra la ruta por su cuenta y solo se lee la misma rejilla de la
        // ruta, así que las casillas se limpian a la vez sin tocar el orden de nada.
        use rayon::prelude::*;
        chunk_map.par_iter_mut().for_each(|(_, meshes)| {
            for mesh in meshes.iter_mut() {
                let name = mesh.name.as_str();
                if is_exempt_from_overlay_clip(name) {
                    continue;
                }
                if name.starts_with("1GRASS_tile_") {
                    clip_terrain_tile_over_route(mesh, &route_grid, &is_tunnel_seg);
                } else if name.starts_with("1ROAD_branch_")
                    || name.starts_with("1DIRT_branch_")
                    || name.starts_with("1GRAVEL_branch_")
                    || name.starts_with("markings_branch_")
                    || name.starts_with("markings_give_way_branch_")
                    || name.starts_with("wear_branch_")
                    || name.starts_with("decals_branch_")
                {
                    let drop_m = if name.starts_with("1ROAD_branch_") { 0.005 } else { 0.04 };
                    clip_branch_mesh_over_route(
                        mesh,
                        &route_grid,
                        &is_tunnel_seg,
                        name.starts_with("markings_")
                            || name.starts_with("wear_")
                            || name.starts_with("decals_"),
                        drop_m,
                    );
                } else {
                    clip_non_carriageway_mesh_over_route(mesh, &route_grid, &is_tunnel_seg);
                }
            }
            meshes.retain(|m| !m.indices.is_empty());
        });
    }
}

fn is_exempt_from_overlay_clip(name: &str) -> bool {
    name.starts_with("1ROAD_main")
        || name.starts_with("1ROAD_junction")
        || name.starts_with("markings_main")
        || name.starts_with("markings_give_way_main")
        || name.starts_with("wear_main")
        || name.starts_with("decals_main")
        || name.starts_with("1WALL_")
        || name.starts_with("guardrail_l_")
        || name.starts_with("guardrail_r_")
        || name.starts_with("bldg_")
        || name.starts_with("roof_")
        || name.starts_with("TREE_")
        || name.starts_with("PROP_")
        || name.starts_with("gantry_")
        || name.starts_with("stage_")
        || name.starts_with("car_")
        || name.starts_with("POST_")
        || name.starts_with("1KERB_")
        // Bay lines of a car park: paint on a drivable slab, grown by the same generator.
        || name.starts_with("bays_parking_")
}

/// Closest route carriageway sample inside `half_width - inset`: `(road_y, is_tunnel)`.
fn route_carriageway_surface_at(
    x: f64,
    z: f64,
    inset_m: f64,
    grid: &RoadSpatialGrid<'_>,
    is_tunnel_seg: &[bool],
) -> Option<(f64, bool)> {
    let candidates = grid.candidates_at(x, z);
    if candidates.is_empty() {
        return None;
    }
    let p = Point2::new(x, z);
    let mut best: Option<(f64, usize, f64)> = None;
    for &seg_idx in candidates {
        let seg = &grid.segments[seg_idx as usize];
        let (d, t, _) = closest_point_on_segment(p, seg.a.xz(), seg.b.xz());
        if d <= seg.half_width - inset_m && best.is_none_or(|b| d < b.0) {
            best = Some((d, seg_idx as usize, t));
        }
    }
    let (_, seg_idx, t) = best?;
    let seg = &grid.segments[seg_idx];
    let center = seg.a.xz().lerp(seg.b.xz(), t);
    let center_y = seg.a.y + (seg.b.y - seg.a.y) * t;
    let dir = seg.dir;
    let right = dir.perp();
    let lat = (p.x - center.x) * right.x + (p.z - center.z) * right.z;
    let road_y = center_y + carriageway_offset(seg.bank_rad, seg.oneway, lat);
    Some((road_y, is_tunnel_seg[seg_idx]))
}

const INTERIOR_BARY_SAMPLES: [[f64; 3]; 13] = [
    [1.0 / 3.0, 1.0 / 3.0, 1.0 / 3.0],
    [0.55, 0.225, 0.225],
    [0.225, 0.55, 0.225],
    [0.225, 0.225, 0.55],
    [0.45, 0.45, 0.10],
    [0.45, 0.10, 0.45],
    [0.10, 0.45, 0.45],
    [0.70, 0.20, 0.10],
    [0.70, 0.10, 0.20],
    [0.20, 0.70, 0.10],
    [0.10, 0.70, 0.20],
    [0.20, 0.10, 0.70],
    [0.10, 0.20, 0.70],
];

fn interpolate_vertex(a: &Vertex, b: &Vertex, c: &Vertex, w: [f64; 3], y_override: f64) -> Vertex {
    let w0 = w[0] as f32;
    let w1 = w[1] as f32;
    let w2 = w[2] as f32;
    let nx = a.normal[0] * w0 + b.normal[0] * w1 + c.normal[0] * w2;
    let ny = a.normal[1] * w0 + b.normal[1] * w1 + c.normal[1] * w2;
    let nz = a.normal[2] * w0 + b.normal[2] * w1 + c.normal[2] * w2;
    let nlen = (nx * nx + ny * ny + nz * nz).sqrt().max(1e-6);
    Vertex {
        pos: [
            a.pos[0] * w0 + b.pos[0] * w1 + c.pos[0] * w2,
            y_override as f32,
            a.pos[2] * w0 + b.pos[2] * w1 + c.pos[2] * w2,
        ],
        normal: [nx / nlen, ny / nlen, nz / nlen],
        uv: [
            a.uv[0] * w0 + b.uv[0] * w1 + c.uv[0] * w2,
            a.uv[1] * w0 + b.uv[1] * w1 + c.uv[1] * w2,
        ],
    }
}

fn clip_terrain_tile_over_route(
    mesh: &mut MeshData,
    route_grid: &RoadSpatialGrid<'_>,
    is_tunnel_seg: &[bool],
) {
    for v in &mut mesh.vertices {
        if let Some((road_y, is_tunnel)) = route_carriageway_surface_at(
            f64::from(v.pos[0]),
            f64::from(v.pos[2]),
            -0.10,
            route_grid,
            is_tunnel_seg,
        ) {
            let vy = f64::from(v.pos[1]);
            if !is_tunnel && vy >= road_y - 0.02 && vy < road_y + 4.2 {
                v.pos[1] = (road_y - 0.14) as f32;
            }
        }
    }

    // Coarse terrain triangles can straddle a narrower road while keeping all 3 vertices outside
    // the carriageway; split offending triangles at an interior point without touching tile seams.
    for _pass in 0..3 {
        let mut next_indices = Vec::with_capacity(mesh.indices.len());
        let mut split_any = false;
        for tri in mesh.indices.as_chunks::<3>().0 {
            let (i0, i1, i2) = (tri[0], tri[1], tri[2]);
            let (v0, v1, v2) = (
                mesh.vertices[i0 as usize],
                mesh.vertices[i1 as usize],
                mesh.vertices[i2 as usize],
            );
            let area2 = ((v1.pos[0] - v0.pos[0]) * (v2.pos[2] - v0.pos[2])
                - (v2.pos[0] - v0.pos[0]) * (v1.pos[2] - v0.pos[2]))
                .abs();
            let mut worst: Option<(f64, [f64; 3], f64)> = None;
            if area2 > 0.2 && mesh.vertices.len() + 1 < u16::MAX as usize {
                for w in INTERIOR_BARY_SAMPLES {
                    let x = f64::from(v0.pos[0]) * w[0]
                        + f64::from(v1.pos[0]) * w[1]
                        + f64::from(v2.pos[0]) * w[2];
                    let y = f64::from(v0.pos[1]) * w[0]
                        + f64::from(v1.pos[1]) * w[1]
                        + f64::from(v2.pos[1]) * w[2];
                    let z = f64::from(v0.pos[2]) * w[0]
                        + f64::from(v1.pos[2]) * w[1]
                        + f64::from(v2.pos[2]) * w[2];
                    if let Some((road_y, is_tunnel)) =
                        route_carriageway_surface_at(x, z, 0.04, route_grid, is_tunnel_seg)
                    {
                        let excess = y - road_y;
                        if !is_tunnel
                            && excess > -0.005
                            && excess < 4.2
                            && worst.is_none_or(|cur| excess > cur.0)
                        {
                            worst = Some((excess, w, road_y));
                        }
                    }
                }
            }
            if let Some((_, w, road_y)) = worst {
                let ic = mesh.vertices.len() as u32;
                mesh.vertices
                    .push(interpolate_vertex(&v0, &v1, &v2, w, road_y - 0.14));
                next_indices.extend_from_slice(&[i0, i1, ic, i1, i2, ic, i2, i0, ic]);
                split_any = true;
            } else {
                next_indices.extend_from_slice(&[i0, i1, i2]);
            }
        }
        mesh.indices = next_indices;
        if !split_any {
            break;
        }
    }
}

fn clip_branch_mesh_over_route(
    mesh: &mut MeshData,
    route_grid: &RoadSpatialGrid<'_>,
    is_tunnel_seg: &[bool],
    is_markings: bool,
    drop_m: f64,
) {
    let mut inside = vec![false; mesh.vertices.len()];
    for (idx, v) in mesh.vertices.iter_mut().enumerate() {
        if let Some((road_y, is_tunnel)) = route_carriageway_surface_at(
            f64::from(v.pos[0]),
            f64::from(v.pos[2]),
            0.0,
            route_grid,
            is_tunnel_seg,
        ) {
            let vy = f64::from(v.pos[1]);
            if !is_tunnel && vy >= road_y - 0.02 && vy < road_y + 1.8 {
                inside[idx] = true;
                v.pos[1] = vy.min(road_y - drop_m) as f32;
            }
        }
    }

    let is_unpaved_branch = drop_m >= 0.02;
    for _pass in 0..2 {
        let mut kept = Vec::with_capacity(mesh.indices.len());
        let mut split_any = false;
        for tri in mesh.indices.as_chunks::<3>().0 {
            let (i0, i1, i2) = (tri[0], tri[1], tri[2]);
            let count_in = usize::from(inside[i0 as usize])
                + usize::from(inside[i1 as usize])
                + usize::from(inside[i2 as usize]);
            if count_in == 3 || ((is_markings || is_unpaved_branch) && count_in >= 2) {
                continue;
            }
            let (v0, v1, v2) = (
                mesh.vertices[i0 as usize],
                mesh.vertices[i1 as usize],
                mesh.vertices[i2 as usize],
            );
            let mut worst: Option<(f64, [f64; 3], f64)> = None;
            for w in INTERIOR_BARY_SAMPLES {
                let x = f64::from(v0.pos[0]) * w[0]
                    + f64::from(v1.pos[0]) * w[1]
                    + f64::from(v2.pos[0]) * w[2];
                let y = f64::from(v0.pos[1]) * w[0]
                    + f64::from(v1.pos[1]) * w[1]
                    + f64::from(v2.pos[1]) * w[2];
                let z = f64::from(v0.pos[2]) * w[0]
                    + f64::from(v1.pos[2]) * w[1]
                    + f64::from(v2.pos[2]) * w[2];
                if let Some((road_y, is_tunnel)) =
                    route_carriageway_surface_at(x, z, 0.05, route_grid, is_tunnel_seg)
                {
                    let excess = y - road_y;
                    if !is_tunnel
                        && excess > 0.002
                        && excess < 1.8
                        && worst.is_none_or(|cur| excess > cur.0)
                    {
                        worst = Some((excess, w, road_y));
                    }
                }
            }
            if let Some((_, w, road_y)) = worst {
                if is_markings || (is_unpaved_branch && count_in >= 1) {
                    continue;
                }
                let area2 = ((v1.pos[0] - v0.pos[0]) * (v2.pos[2] - v0.pos[2])
                    - (v2.pos[0] - v0.pos[0]) * (v1.pos[2] - v0.pos[2]))
                    .abs();
                if area2 > 0.1 && mesh.vertices.len() + 1 < u16::MAX as usize {
                    let ic = mesh.vertices.len() as u32;
                    mesh.vertices
                        .push(interpolate_vertex(&v0, &v1, &v2, w, road_y - drop_m));
                    inside.push(true);
                    kept.extend_from_slice(&[i0, i1, ic, i1, i2, ic, i2, i0, ic]);
                    split_any = true;
                    continue;
                }
            }
            kept.extend_from_slice(&[i0, i1, i2]);
        }
        mesh.indices = kept;
        if !split_any {
            break;
        }
    }
}

fn clip_non_carriageway_mesh_over_route(
    mesh: &mut MeshData,
    route_grid: &RoadSpatialGrid<'_>,
    is_tunnel_seg: &[bool],
) {
    let mut inside = vec![false; mesh.vertices.len()];
    for (idx, v) in mesh.vertices.iter_mut().enumerate() {
        if let Some((road_y, is_tunnel)) = route_carriageway_surface_at(
            f64::from(v.pos[0]),
            f64::from(v.pos[2]),
            0.08,
            route_grid,
            is_tunnel_seg,
        ) {
            let vy = f64::from(v.pos[1]);
            if !is_tunnel && vy >= road_y - 0.02 && vy < road_y + 4.2 {
                inside[idx] = true;
                v.pos[1] = (road_y - 0.14) as f32;
            }
        }
    }

    let mut kept = Vec::with_capacity(mesh.indices.len());
    for tri in mesh.indices.as_chunks::<3>().0 {
        let (i0, i1, i2) = (tri[0], tri[1], tri[2]);
        let count_in = usize::from(inside[i0 as usize])
            + usize::from(inside[i1 as usize])
            + usize::from(inside[i2 as usize]);
        if count_in >= 2 {
            continue;
        }
        let (v0, v1, v2) = (
            mesh.vertices[i0 as usize],
            mesh.vertices[i1 as usize],
            mesh.vertices[i2 as usize],
        );
        let intrudes = INTERIOR_BARY_SAMPLES.iter().any(|w| {
            let x = f64::from(v0.pos[0]) * w[0]
                + f64::from(v1.pos[0]) * w[1]
                + f64::from(v2.pos[0]) * w[2];
            let y = f64::from(v0.pos[1]) * w[0]
                + f64::from(v1.pos[1]) * w[1]
                + f64::from(v2.pos[1]) * w[2];
            let z = f64::from(v0.pos[2]) * w[0]
                + f64::from(v1.pos[2]) * w[1]
                + f64::from(v2.pos[2]) * w[2];
            route_carriageway_surface_at(x, z, 0.08, route_grid, is_tunnel_seg)
                .is_some_and(|(road_y, is_tunnel)| !is_tunnel && y >= road_y + 0.005 && y < road_y + 4.2)
        });
        if intrudes {
            continue;
        }
        kept.extend_from_slice(&[i0, i1, i2]);
    }
    mesh.indices = kept;
}

/// Checks the generated scene against the carriageway integrity rule: no mesh other than a
/// carriageway (the lane of the stage: `1ROAD_*`, or the dirty or gravelly one of an unpaved
/// stage), road marking (`markings_*`), or junction platform (`1ROAD_junction_*`) may sit above a
/// route carriageway across its width.
pub fn find_carriageway_overlays(scene: &GeneratedScene) -> Vec<CarriagewayOverlay> {
    let mut road_tris: Vec<[Point3; 3]> = Vec::new();
    let has_main = scene
        .chunks
        .iter()
        .flat_map(|c| &c.meshes)
        .any(|m| m.name.starts_with("1ROAD_main"));
    for chunk in &scene.chunks {
        for mesh in &chunk.meshes {
            let is_route_road = if has_main {
                mesh.name.starts_with("1ROAD_main")
            } else {
                // Without a `1ROAD_main` the lane is whatever surface the stage is paved with: a
                // gravel or dirt stage has no tarmac under its wheels, and asking for `1ROAD_`
                // left this guard with nothing to compare against.
                is_drivable_mesh_name(&mesh.name) && !mesh.name.starts_with("1ROAD_junction")
            };
            if !is_route_road {
                continue;
            }
            for tri in mesh.indices.as_chunks::<3>().0 {
                let a = mesh.vertices[tri[0] as usize].pos;
                let b = mesh.vertices[tri[1] as usize].pos;
                let c = mesh.vertices[tri[2] as usize].pos;
                road_tris.push([
                    Point3::new(f64::from(a[0]), f64::from(a[1]), f64::from(a[2])),
                    Point3::new(f64::from(b[0]), f64::from(b[1]), f64::from(b[2])),
                    Point3::new(f64::from(c[0]), f64::from(c[1]), f64::from(c[2])),
                ]);
            }
        }
    }
    if road_tris.is_empty() {
        return Vec::new();
    }

    const CELL: f64 = 4.0;
    let mut grid: HashMap<(i32, i32), Vec<usize>> = HashMap::new();
    for (idx, [a, b, c]) in road_tris.iter().enumerate() {
        let gx0 = (a.x.min(b.x).min(c.x) / CELL).floor() as i32;
        let gx1 = (a.x.max(b.x).max(c.x) / CELL).floor() as i32;
        let gz0 = (a.z.min(b.z).min(c.z) / CELL).floor() as i32;
        let gz1 = (a.z.max(b.z).max(c.z) / CELL).floor() as i32;
        for gx in gx0..=gx1 {
            for gz in gz0..=gz1 {
                grid.entry((gx, gz)).or_default().push(idx);
            }
        }
    }

    let sample_road_y = |x: f64, z: f64| -> Option<f64> {
        let key = ((x / CELL).floor() as i32, (z / CELL).floor() as i32);
        let list = grid.get(&key)?;
        let p = Point2::new(x, z);
        let mut best: Option<f64> = None;
        for &tri_idx in list {
            let [a, b, c] = road_tris[tri_idx];
            let (ax, az, bx, bz, cx, cz) = (a.x, a.z, b.x, b.z, c.x, c.z);
            let det = (bz - cz) * (ax - cx) + (cx - bx) * (az - cz);
            if det.abs() < 1e-10 {
                continue;
            }
            let l1 = ((bz - cz) * (p.x - cx) + (cx - bx) * (p.z - cz)) / det;
            let l2 = ((cz - az) * (p.x - cx) + (ax - cx) * (p.z - cz)) / det;
            let l3 = 1.0 - l1 - l2;
            if l1 >= -1e-4 && l2 >= -1e-4 && l3 >= -1e-4 {
                let ry = l1 * a.y + l2 * b.y + l3 * c.y;
                best = Some(best.map_or(ry, |prev| prev.max(ry)));
            }
        }
        best
    };

    let inside_road_interior = |x: f64, z: f64| -> Option<f64> {
        let ry = sample_road_y(x, z)?;
        // A 0.08 m cardinal probe ignores flush outer-edge seams (curbs, shoulders) while keeping
        // any interior point across the carriageway width.
        let r = 0.08;
        if sample_road_y(x + r, z).is_some()
            && sample_road_y(x - r, z).is_some()
            && sample_road_y(x, z + r).is_some()
            && sample_road_y(x, z - r).is_some()
        {
            Some(ry)
        } else {
            None
        }
    };

    let mut report: BTreeMap<String, (f32, usize)> = BTreeMap::new();
    for chunk in &scene.chunks {
        for mesh in &chunk.meshes {
            let name = mesh.name.as_str();
            let allowed = name.starts_with("1ROAD_")
                || name.starts_with("markings_")
                || name.starts_with("wear_")
                || name.starts_with("decals_")
                || name.starts_with("1WALL_")
                || name.starts_with("guardrail_l_")
                || name.starts_with("guardrail_r_")
                || name.starts_with("bldg_")
                || name.starts_with("roof_")
                || name.starts_with("TREE_")
                || name.starts_with("PROP_")
                || name.starts_with("gantry_")
                || name.starts_with("stage_")
                || name.starts_with("car_")
                || name.starts_with("POST_")
                || name.starts_with("1KERB_")
                // Bay lines of a car park, laid on its own paved slab.
                || name.starts_with("bays_parking_");
            if allowed {
                continue;
            }
            for tri in mesh.indices.as_chunks::<3>().0 {
                let v0 = mesh.vertices[tri[0] as usize].pos;
                let v1 = mesh.vertices[tri[1] as usize].pos;
                let v2 = mesh.vertices[tri[2] as usize].pos;
                for w in [
                    [1.0, 0.0, 0.0],
                    [0.0, 1.0, 0.0],
                    [0.0, 0.0, 1.0],
                    [1.0 / 3.0, 1.0 / 3.0, 1.0 / 3.0],
                    [0.5, 0.5, 0.0],
                    [0.5, 0.0, 0.5],
                    [0.0, 0.5, 0.5],
                ] {
                    let x = f64::from(v0[0]) * w[0]
                        + f64::from(v1[0]) * w[1]
                        + f64::from(v2[0]) * w[2];
                    let y = f64::from(v0[1]) * w[0]
                        + f64::from(v1[1]) * w[1]
                        + f64::from(v2[1]) * w[2];
                    let z = f64::from(v0[2]) * w[0]
                        + f64::from(v1[2]) * w[1]
                        + f64::from(v2[2]) * w[2];
                    if let Some(ry) = inside_road_interior(x, z) {
                        let excess = y - ry;
                        if excess > 0.01 && excess < 4.2 {
                            let entry = report.entry(mesh.name.clone()).or_insert((0.0, 0));
                            entry.0 = entry.0.max(excess as f32);
                            entry.1 += 1;
                        }
                    }
                }
            }
        }
    }

    report
        .into_iter()
        .map(|(mesh_name, (max_excess_m, sample_count))| CarriagewayOverlay {
            mesh_name,
            max_excess_m,
            sample_count,
        })
        .collect()
}

#[cfg(test)]
mod bridge_kind_tests {
    use super::*;

    /// Un vano corto de un camino rural sin más etiquetas: el puente viejo de sillería.
    #[test]
    fn a_short_untagged_crossing_of_a_minor_rural_road_is_a_masonry_arch() {
        for kind in [
            HighwayKind::Tertiary,
            HighwayKind::Unclassified,
            HighwayKind::Track,
        ] {
            assert_eq!(
                BridgeKind::classify(BridgeStructure::Unspecified, 20.0, kind, false),
                BridgeKind::MasonryArch,
                "un vano de 20 m en {kind:?} tiene que ser un arco de piedra"
            );
        }
    }

    #[test]
    fn a_long_span_is_a_deck_whatever_the_road() {
        for kind in [
            HighwayKind::Tertiary,
            HighwayKind::Unclassified,
            HighwayKind::Track,
        ] {
            assert_eq!(
                BridgeKind::classify(
                    BridgeStructure::Unspecified,
                    MASONRY_ARCH_MAX_SPAN_M + 0.5,
                    kind,
                    false
                ),
                BridgeKind::Deck,
                "un vano largo no es el cruce corto de un puente viejo"
            );
        }
    }

    #[test]
    fn a_main_road_is_a_deck_however_short_the_span() {
        for kind in [
            HighwayKind::Motorway,
            HighwayKind::Primary,
            HighwayKind::Secondary,
            HighwayKind::Residential,
        ] {
            assert_eq!(
                BridgeKind::classify(BridgeStructure::Unspecified, 12.0, kind, false),
                BridgeKind::Deck,
                "una vía {kind:?} no cruza con arcos de sillería"
            );
        }
    }

    #[test]
    fn an_untagged_span_inside_a_village_is_a_deck() {
        // Una travesía de pueblo no lleva arcos de sillería: si no viene etiquetada, es una losa.
        assert_eq!(
            BridgeKind::classify(
                BridgeStructure::Unspecified,
                15.0,
                HighwayKind::Unclassified,
                true
            ),
            BridgeKind::Deck
        );
    }

    #[test]
    fn the_tag_wins_over_everything_the_span_and_the_road_say() {
        assert_eq!(
            BridgeKind::classify(
                BridgeStructure::MasonryArch,
                MASONRY_ARCH_MAX_SPAN_M * 3.0,
                HighwayKind::Primary,
                true
            ),
            BridgeKind::MasonryArch,
            "un arco etiquetado es de piedra aunque el vano sea largo"
        );
        assert_eq!(
            BridgeKind::classify(BridgeStructure::Deck, 10.0, HighwayKind::Track, false),
            BridgeKind::Deck,
            "un puente viga etiquetado no se disfraza de arco por ser corto"
        );
    }

    #[test]
    fn the_arches_of_a_span_are_one_per_twelve_or_fifteen_metres() {
        assert_eq!(BridgeKind::arch_count(8.0), 1);
        assert_eq!(BridgeKind::arch_count(20.0), 1);
        assert_eq!(BridgeKind::arch_count(27.0), 2);
        assert_eq!(BridgeKind::arch_count(40.0), 3);
    }

    #[test]
    fn arches_spring_from_the_water_and_keep_their_abutments() {
        // Vano de 24 m, agua a cota 90 y sitio de sobra bajo el tablero: un arco de medio punto
        // con dos estribos de 2,5 m, que arranca en el agua y sube su radio en la clave.
        let span = StoneArchSpan::new(24.0, 1, 90.0, 105.0, 2.5).expect("arco");
        let arch = span.arches[0];
        assert_eq!(arch.s0, 2.5);
        assert!((arch.s1 - 21.5).abs() < 1e-9, "el arco acaba en {}", arch.s1);
        assert!((arch.rise - 9.5).abs() < 1e-9, "medio punto: radio 9,5 m");
        assert!((arch.intrados_y(12.0) - 99.5).abs() < 1e-9);
        // En los dos arranques el intradós está a la cota del agua.
        assert!((arch.intrados_y(arch.s0) - 90.0).abs() < 1e-9);
        assert!((arch.intrados_y(arch.s1) - 90.0).abs() < 1e-9);
    }

    #[test]
    fn a_low_deck_flattens_the_arch_instead_of_pushing_through_it() {
        // Solo 3 m entre el agua y el tablero: el arco escarza, no atraviesa la calzada.
        let span = StoneArchSpan::new(24.0, 1, 90.0, 93.0, 2.5).expect("arco");
        let arch = span.arches[0];
        assert!(
            (arch.rise - 3.0).abs() < 1e-6,
            "el arco sube {:.2} m y el tablero deja 3",
            arch.rise
        );
        // Y sigue siendo un arco: la clave queda justo bajo el límite y los arranques en el agua.
        assert!((arch.intrados_y((arch.s0 + arch.s1) * 0.5) - 93.0).abs() < 1e-6);
    }
}

#[cfg(test)]
mod route_profile_tests {
    use super::*;

    /// Recorrido con paso de 2,5 m en una curva cerrada y 8 m en la recta que la sigue, como en
    /// un cruce de pueblo: el filtro no puede desplazar la rasante hacia el lado que tiene más
    /// muestras.
    fn mixed_stations() -> Vec<f64> {
        let mut stations = vec![0.0];
        let steps: Vec<f64> = std::iter::repeat_n(2.5, 40)
            .chain(std::iter::repeat_n(8.0, 40))
            .chain(std::iter::repeat_n(2.5, 40))
            .collect();
        for step in steps {
            stations.push(stations.last().unwrap() + step);
        }
        stations
    }

    #[test]
    fn a_profile_with_mixed_sample_steps_keeps_its_grade() {
        let stations = mixed_stations();
        let ramp: Vec<f64> = stations.iter().map(|s| 100.0 + 0.08 * s).collect();
        let out = smooth_route_profile(&ramp, &stations, &[]);
        let end = stations[stations.len() - 1];
        // Los extremos del recorrido quedan fijos (son la salida y la meta) y el filtro no los
        // mueve; se mira el interior, donde sí manda la densidad de muestras.
        let interior = stations
            .iter()
            .enumerate()
            .filter(|(_, &station)| station > 60.0 && station < end - 60.0);
        let (worst, station) = interior.fold((0.0_f64, 0.0_f64), |(worst, at), (i, &station)| {
            let deviation = (out[i] - ramp[i]).abs();
            if deviation > worst {
                (deviation, station)
            } else {
                (worst, at)
            }
        });
        assert!(
            worst <= 0.01,
            "la rasante dibujada se separa {worst:.3} m de la resuelta en s={station:.1}"
        );
    }

    #[test]
    fn a_step_in_the_profile_is_still_smoothed() {
        let stations: Vec<f64> = (0..60).map(|i| i as f64 * 4.0).collect();
        let mut y = vec![100.0; 60];
        for value in y.iter_mut().skip(30) {
            *value = 101.0;
        }
        let out = smooth_route_profile(&y, &stations, &[]);
        assert!(
            (out[30] - y[30]).abs() > 0.2,
            "el filtro no suaviza el escalón: out[30]={}",
            out[30]
        );
    }

    #[test]
    fn a_step_of_the_solved_profile_does_not_come_back_through_the_fence() {
        // Un cruce que sale del terreno cuatro metros por encima de sus accesos: la rasante dibujada
        // puede abrir el cambio de pendiente en un acuerdo vertical, pero no puede dibujar el muro.
        let stations: Vec<f64> = (0..120).map(|i| i as f64 * 4.0).collect();
        let mut y: Vec<f64> = stations.iter().map(|s| 100.0 + 0.02 * s).collect();
        for value in y.iter_mut().skip(60) {
            *value += 4.0;
        }
        let out = smooth_route_profile(&y, &stations, &[]);
        let worst = out
            .windows(2)
            .zip(stations.windows(2))
            .map(|(pair, span)| ((pair[1] - pair[0]) / (span[1] - span[0]).max(0.5)).abs())
            .fold(0.0_f64, f64::max);
        assert!(
            worst <= 0.16,
            "el escalón de 4 m vuelve al perfil dibujado con una pendiente de {worst:.2}"
        );
    }

    /// Sharpest vertical curvature the drawn profile still has, `1/m`: the second difference over
    /// the two spacings around each vertex, `(g[i+1] - g[i]) / d`.
    fn worst_curvature(y: &[f64], stations: &[f64]) -> f64 {
        let mut worst = 0.0_f64;
        for i in 1..y.len() - 1 {
            let d1 = (stations[i] - stations[i - 1]).max(0.1);
            let d2 = (stations[i + 1] - stations[i]).max(0.1);
            let g1 = (y[i] - y[i - 1]) / d1;
            let g2 = (y[i + 1] - y[i]) / d2;
            worst = worst.max((g2 - g1).abs() / (0.5 * (d1 + d2)));
        }
        worst
    }

    /// The drawn profile every metre, so a test can measure it the way `audit` does.
    fn at_one_metre(y: &[f64], stations: &[f64]) -> Vec<f64> {
        let last = stations[stations.len() - 1];
        let mut out = Vec::new();
        let mut s = 0.0_f64;
        let mut i = 0;
        while s <= last {
            while i + 1 < stations.len() - 1 && stations[i + 1] < s {
                i += 1;
            }
            let span = (stations[i + 1] - stations[i]).max(1e-9);
            let t = ((s - stations[i]) / span).clamp(0.0, 1.0);
            out.push(y[i] + (y[i + 1] - y[i]) * t);
            s += 1.0;
        }
        out
    }

    /// `p95` of the high-pass size of `audit`: the profile minus the mean of the 41 samples around
    /// it, at a one-metre step.
    fn high_pass_p95(y: &[f64]) -> f64 {
        let half = 20;
        let mut sizes = Vec::with_capacity(y.len());
        for i in 0..y.len() {
            let from = i.saturating_sub(half);
            let to = (i + half).min(y.len() - 1);
            let mean = y[from..=to].iter().sum::<f64>() / (to - from + 1) as f64;
            sizes.push((y[i] - mean).abs());
        }
        sizes.sort_by(f64::total_cmp);
        sizes[(sizes.len() as f64 * 0.95) as usize]
    }

    /// A crest of the ground, `rise` metres over `span` metres, on a grade.
    fn crest(station: f64, at: f64, span: f64, rise: f64) -> f64 {
        let d = (station - at) / (0.5 * span);
        if d.abs() >= 1.0 {
            0.0
        } else {
            rise * (1.0 - d * d)
        }
    }

    #[test]
    fn a_real_crest_keeps_its_height_and_its_sides_become_a_vertical_curve() {
        // Un repecho de 0,25 m en 60 m de terreno al 5 % —lo que un puerto de montaña tiene de
        // verdad— y, quinientos metros más allá, el cambio de pendiente donde acaba la rasante de
        // una vía y empieza la de la siguiente: un 3 % que basta para que el acuerdo se abra
        // entero dentro del terraplén que el perfil se permite.
        let stations: Vec<f64> = (0..=300).map(|i| i as f64 * 4.0).collect();
        let y: Vec<f64> = stations
            .iter()
            .map(|&s| {
                let base = if s <= 900.0 {
                    0.05 * s
                } else {
                    0.05 * 900.0 + 0.08 * (s - 900.0)
                };
                100.0 + base + crest(s, 400.0, 60.0, 0.25)
            })
            .collect();
        let out = smooth_route_profile(&y, &stations, &[]);
        // La clave del repecho sigue donde estaba: el suavizado por distancia redondea sus aristas
        // unos centímetros (un gaussiano de ocho metros baja la clave de un repecho de veinticinco
        // centímetros en sesenta metros) y el acuerdo vertical no se lleva el repecho.
        assert!(
            (out[100] - y[100]).abs() < 0.08,
            "la clave del repecho se mueve {:.3} m",
            out[100] - y[100]
        );
        let prominence = |values: &[f64]| values[100] - 0.5 * (values[85] + values[115]);
        // El repecho pierde algo de relieve: un gaussiano de ocho metros sobre un repecho de
        // veinticinco centímetros en sesenta metros se lleva la cuarta parte, que es lo que el
        // perfil dibujado suaviza a propósito. Lo que no puede es borrarlo.
        assert!(
            prominence(&out) >= 0.7 * prominence(&y),
            "el repecho pierde altura: {:.3} m de {:.3}",
            prominence(&out),
            prominence(&y)
        );
        let kv = 1.0 / worst_curvature(&out, &stations);
        assert!(
            kv >= 0.95 * ROUTE_PROFILE_MIN_KV_M,
            "el cambio de pendiente queda con Kv {kv:.0} m, más cerrado que {ROUTE_PROFILE_MIN_KV_M}"
        );
    }

    #[test]
    fn a_grade_break_becomes_a_vertical_curve() {
        // Un 5 % de bajada que pasa a un 1 % de bajada en cuatro metros: así termina el perfil de
        // una vía donde empieza el de la siguiente.
        let stations: Vec<f64> = (0..150).map(|i| i as f64 * 4.0).collect();
        let y: Vec<f64> = stations
            .iter()
            .map(|&s| {
                if s <= 300.0 {
                    100.0 - 0.05 * s
                } else {
                    100.0 - 0.05 * 300.0 - 0.01 * (s - 300.0)
                }
            })
            .collect();
        let out = smooth_route_profile(&y, &stations, &[]);
        let kv = 1.0 / worst_curvature(&out, &stations);
        assert!(
            kv >= 0.95 * ROUTE_PROFILE_MIN_KV_M,
            "el cambio de pendiente queda con Kv {kv:.0} m"
        );
        // Las dos pendientes siguen donde estaban: el acuerdo se abre hacia los lados, no se
        // come el repecho ni la bajada.
        let grade = |from: usize, to: usize| (out[to] - out[from]) / (stations[to] - stations[from]);
        assert!(
            (grade(0, 40) + 0.05).abs() < 0.002,
            "la bajada es {:.4}",
            grade(0, 40)
        );
        assert!(
            (grade(110, 149) + 0.01).abs() < 0.002,
            "la bajada final es {:.4}",
            grade(110, 149)
        );
    }

    #[test]
    fn a_step_at_a_tile_seam_leaves_no_step_behind() {
        // Dos teselas del MDT que no casan: un escalón de 6 cm en un vértice.
        let stations: Vec<f64> = (0..200).map(|i| i as f64 * 4.0).collect();
        let y: Vec<f64> = stations
            .iter()
            .map(|&s| 100.0 + 0.04 * s + if s >= 400.0 { 0.06 } else { 0.0 })
            .collect();
        let out = smooth_route_profile(&y, &stations, &[]);
        let kv = 1.0 / worst_curvature(&out, &stations);
        assert!(
            kv >= 0.95 * ROUTE_PROFILE_MIN_KV_M,
            "el escalón deja Kv {kv:.0} m"
        );
        // Y no arrastra la rasante: el escalón se reparte en un acuerdo de decenas de metros, así
        // que a 150 m del empalme no queda ni un centímetro.
        assert!(
            (out[0] - y[0]).abs() < 0.005 && (out[199] - y[199]).abs() < 0.005,
            "los extremos del recorrido se mueven: {:.3} y {:.3}",
            out[0] - y[0],
            out[199] - y[199]
        );
    }

    #[test]
    fn a_break_that_would_need_metres_of_fill_keeps_its_short_curve() {
        // Un 5 % de subida que pasa a un 10 % de bajada: abrirlo a `Kv` 1500 pediría más de cuatro
        // metros de terraplén bajo el acuerdo, y este perfil no rellena más de lo que le deja
        // `ROUTE_PROFILE_MAX_LIFT_M`. El acuerdo se abre lo que cabe y el codo conserva el resto de
        // su filo.
        let stations: Vec<f64> = (0..300).map(|i| i as f64 * 4.0).collect();
        let y: Vec<f64> = stations
            .iter()
            .map(|&s| {
                let grade = if s < 600.0 { 0.05 } else { -0.10 };
                100.0 + grade * (s - 600.0)
            })
            .collect();
        let out = smooth_route_profile(&y, &stations, &[]);
        let worst = out
            .iter()
            .zip(&y)
            .map(|(a, b)| (a - b).abs())
            .fold(0.0_f64, f64::max);
        assert!(
            worst <= ROUTE_PROFILE_MAX_LIFT_M + 1e-9,
            "la rasante se separa {worst:.2} m de la resuelta"
        );
        assert!(
            worst > 0.9 * ROUTE_PROFILE_MAX_LIFT_M,
            "el codo no llega al tope ({worst:.2} m): el caso no prueba nada"
        );
        // Y el cambio de pendiente se abre lo que el relleno deja: la curvatura del codo baja.
        let before = worst_curvature(&y, &stations);
        let after = worst_curvature(&out, &stations);
        assert!(
            after < 0.9 * before,
            "la curvatura del codo apenas baja: {before:.4} -> {after:.4} 1/m"
        );
    }

    /// The fill the drawn profile opens a grade break with is not allowed into a pinned stretch: the
    /// solver fixed those heights (a deck, the road under a bridge) at the clearance it needs.
    #[test]
    fn the_pinned_stations_take_none_of_the_fill() {
        let stations: Vec<f64> = (0..300).map(|i| i as f64 * 4.0).collect();
        let y: Vec<f64> = stations
            .iter()
            .map(|&s| {
                let grade = if s < 600.0 { 0.05 } else { -0.10 };
                100.0 + grade * (s - 600.0)
            })
            .collect();
        let pins: Vec<bool> = stations
            .iter()
            .map(|&s| (s - 600.0).abs() <= ROUTE_PROFILE_PIN_REACH_M)
            .collect();
        let out = smooth_route_profile(&y, &stations, &[]);
        let pinned = smooth_route_profile(&y, &stations, &pins);
        let break_index = 150;
        assert!(
            (out[break_index] - y[break_index]).abs() > 1.4,
            "sin clavar, el acuerdo no llega al tope: {:.3} m",
            out[break_index] - y[break_index]
        );
        assert!(
            (pinned[break_index] - y[break_index]).abs() < 0.9,
            "la franja clavada se rellena {:.3} m",
            pinned[break_index] - y[break_index]
        );
    }

    #[test]
    fn the_road_under_a_bridge_keeps_its_clearance() {
        // Un cauce de cuarenta metros cruza la carretera al 5 %: la vía baja al cauce y vuelve a
        // subir, y el cruce queda en el fondo. El despeje bajo el puente ya está resuelto, así que
        // el acuerdo vertical no puede rellenar ese fondo.
        let stations: Vec<f64> = (0..200).map(|i| i as f64 * 4.0).collect();
        let crossing = 400.0;
        let y: Vec<f64> = stations
            .iter()
            .map(|&s| {
                let d = (s - crossing) / 20.0;
                100.0 + 0.05 * s - if d.abs() < 1.0 { 0.8 * (1.0 - d * d) } else { 0.0 }
            })
            .collect();
        let pins: Vec<bool> = stations
            .iter()
            .map(|&s| (s - crossing).abs() <= ROUTE_PROFILE_PIN_REACH_M)
            .collect();
        let out = smooth_route_profile(&y, &stations, &pins);
        let bottom = (crossing / 4.0) as usize;
        // El filtro de cinco puntos de siempre redondea el fondo unas décimas; el acuerdo vertical
        // no le añade nada más.
        assert!(
            (out[bottom] - y[bottom]).abs() < 0.30,
            "el fondo del cauce se mueve {:.3} m y el despeje se come",
            out[bottom] - y[bottom]
        );
        // Sin clavar el cruce, el acuerdo se lleva el fondo: es lo que este pin evita.
        let loose = smooth_route_profile(&y, &stations, &[]);
        assert!(
            (loose[bottom] - out[bottom]).abs() > 0.05,
            "sin clavar el cruce el fondo apenas se mueve ({:.3} m): el caso no prueba nada",
            loose[bottom] - out[bottom]
        );
    }

    #[test]
    fn the_drawn_profile_is_as_calm_as_a_road() {
        // Un recorrido de 3 km al 5 % con el vaivén del terreno de debajo: 35 cm cada 70 m y 15 cm
        // cada 35 m. Es lo que un coche acusa como nervio, y es lo que mide `audit` con su
        // componente de alta frecuencia.
        let stations: Vec<f64> = (0..=1000).map(|i| i as f64 * 3.0).collect();
        let y: Vec<f64> = stations
            .iter()
            .map(|&s| {
                300.0 + 0.05 * s
                    + 0.35 * (2.0 * std::f64::consts::PI * s / 70.0).sin()
                    + 0.15 * (2.0 * std::f64::consts::PI * s / 35.0 + 1.0).sin()
            })
            .collect();
        let out = smooth_route_profile(&y, &stations, &[]);
        let before = high_pass_p95(&at_one_metre(&y, &stations));
        let after = high_pass_p95(&at_one_metre(&out, &stations));
        assert!(
            before > 0.10,
            "el caso de prueba tiene que ser áspero de partida: {before:.3} m"
        );
        assert!(
            after <= 0.08,
            "la rasante dibujada queda en {after:.3} m de p95"
        );
        // Y la tendencia larga es la misma: en 200 m no se mueve más de 6 cm.
        let trend = |values: &[f64]| -> Vec<f64> {
            (0..values.len())
                .map(|i| {
                    let from = i.saturating_sub(100);
                    let to = (i + 100).min(values.len() - 1);
                    values[from..=to].iter().sum::<f64>() / (to - from + 1) as f64
                })
                .collect()
        };
        let a = trend(&at_one_metre(&y, &stations));
        let b = trend(&at_one_metre(&out, &stations));
        let worst = a
            .iter()
            .zip(&b)
            .map(|(p, q)| (p - q).abs())
            .fold(0.0_f64, f64::max);
        assert!(worst <= 0.06, "la tendencia de 200 m se mueve {worst:.3} m");
    }
}

/// El refinado del terreno consulta una rejilla de la vía recortada al alcance que necesita; el
/// resultado no puede cambiar porque el tramo que cubre el punto esté en las dos.
#[cfg(test)]
mod refine_grid_tests {
    use super::*;

    fn segment(a: [f64; 3], b: [f64; 3], half_width: f64) -> SurfaceRoadSegment {
        let (a, b) = (
            Point3::new(a[0], a[1], a[2]),
            Point3::new(b[0], b[1], b[2]),
        );
        SurfaceRoadSegment {
            a,
            b,
            half_width,
            edge_idx: 0,
            bank_rad: 0.0,
            oneway: false,
            urban: false,
            class: road_class(HighwayKind::Secondary),
            priority: give_way_rank(HighwayKind::Secondary),
            is_main: true,
            is_asphalt: true,
            dir: b.xz().sub(a.xz()).normalized(),
        }
    }

    /// Un punto que cae a menos de `VERGE_REFINE_REACH_M` del borde de la calzada sigue viendo la
    /// vía en la rejilla recortada: si no la viera, el refinado dejaría de partir ahí la malla y la
    /// cara del talud quedaría colgada.
    #[test]
    fn a_point_within_reach_still_sees_the_carriageway() {
        let segs = vec![segment([0.0, 100.0, 0.0], [40.0, 100.0, 0.0], 3.5)];
        let near = RoadSpatialGrid::new(&segs, 8.0, REFINE_GRID_PAD_M);
        // Justo en el borde del alcance, y un poco más cerca.
        for distance in [VERGE_REFINE_REACH_M - 0.01, 4.0, 0.0] {
            let z = 3.5 + distance;
            assert!(
                road_edge_distance(0.0, z, &near, VERGE_REFINE_REACH_M).is_some(),
                "a {distance} m del borde el refinado tiene que ver la vía"
            );
        }
    }

    /// Y pasado el alcance no la ve: la rejilla recortada no puede alargar el refinado más allá de
    /// donde llegaba antes.
    #[test]
    fn a_point_past_the_reach_is_not_refined() {
        let segs = vec![segment([0.0, 100.0, 0.0], [40.0, 100.0, 0.0], 3.5)];
        let near = RoadSpatialGrid::new(&segs, 8.0, REFINE_GRID_PAD_M);
        let z = 3.5 + VERGE_REFINE_REACH_M + 2.0;
        assert!(road_edge_distance(0.0, z, &near, VERGE_REFINE_REACH_M).is_none());
    }
}

#[cfg(test)]
mod roof_detail_tests {
    use super::*;

    /// Vertices of the hut and the tank of a house with this footprint.
    fn details(poly: &[Point2]) -> Vec<Vertex> {
        let mesh = |name: &str| {
            MeshData::new(
                name.to_string(),
                "wall".to_string(),
                SurfaceKind::Wall,
                MeshMaterial::Asphalt,
                false,
            )
        };
        let (mut walls, mut roof) = (mesh("walls"), mesh("roof"));
        emit_roof_details(poly, Point2::new(0.0, 0.0), 6.0, 12, 0.5, &mut walls, &mut roof);
        walls.vertices.into_iter().chain(roof.vertices).collect()
    }

    #[test]
    fn nothing_hangs_over_the_empty_corner_of_an_l() {
        let rectangle = [(0.0, 0.0), (16.0, 0.0), (16.0, 12.0), (0.0, 12.0)];
        let whole: Vec<Point2> = rectangle.iter().map(|&(x, z)| Point2::new(x, z)).collect();
        let complete = details(&whole).len();
        let mut dropped = 0;
        for (flip_x, flip_z) in [(false, false), (true, false), (false, true), (true, true)] {
            // The same house without a quarter of it, each corner in turn.
            let ell: Vec<Point2> =
                [(0.0, 0.0), (16.0, 0.0), (16.0, 6.0), (8.0, 6.0), (8.0, 12.0), (0.0, 12.0)]
                    .iter()
                    .map(|&(x, z)| {
                        Point2::new(
                            if flip_x { 16.0 - x } else { x },
                            if flip_z { 12.0 - z } else { z },
                        )
                    })
                    .collect();
            let vertices = details(&ell);
            dropped += usize::from(vertices.len() < complete);
            for v in &vertices {
                let at = Point2::new(f64::from(v.pos[0]), f64::from(v.pos[2]));
                assert!(stands_on_roof(&ell, at, 0.0, 0.0), "in the air at {:?}", v.pos);
            }
        }
        assert!(complete > 0 && dropped > 0, "{complete} vertices whole, {dropped} cut");
    }
}

#[cfg(test)]
mod clip_tests {
    use super::*;

    fn vertex(x: f64, z: f64) -> Vertex {
        Vertex {
            pos: [x as f32, 10.0, z as f32],
            normal: [0.0, 1.0, 0.0],
            uv: [0.0, 0.0],
        }
    }

    fn platform(hull: &[Point2]) -> PlatformSpec {
        let mut bbox = [
            f64::INFINITY,
            f64::INFINITY,
            f64::NEG_INFINITY,
            f64::NEG_INFINITY,
        ];
        for p in hull {
            bbox[0] = bbox[0].min(p.x);
            bbox[1] = bbox[1].min(p.z);
            bbox[2] = bbox[2].max(p.x);
            bbox[3] = bbox[3].max(p.z);
        }
        PlatformSpec {
            group_idx: 0,
            center: Point2::new((bbox[0] + bbox[2]) * 0.5, (bbox[1] + bbox[3]) * 0.5),
            hull: hull.to_vec(),
            bbox,
            y_min: 0.0,
            y_max: 20.0,
            boundary_hits: vec![Vec::new(); hull.len()],
            material_votes: HashMap::new(),
            emitted_tris: Vec::new(),
        }
    }

    fn covered(tris: &[[Vertex; 3]], p: Point2) -> bool {
        tris.iter().any(|t| {
            let (a, b, c) = (
                Point2::new(f64::from(t[0].pos[0]), f64::from(t[0].pos[2])),
                Point2::new(f64::from(t[1].pos[0]), f64::from(t[1].pos[2])),
                Point2::new(f64::from(t[2].pos[0]), f64::from(t[2].pos[2])),
            );
            point_in_triangle_xz(p, a, b, c)
        })
    }

    fn point_in_triangle_xz(p: Point2, a: Point2, b: Point2, c: Point2) -> bool {
        let d1 = (b - a).cross(p - a);
        let d2 = (c - b).cross(p - b);
        let d3 = (a - c).cross(p - c);
        let neg = d1 < -1e-9 || d2 < -1e-9 || d3 < -1e-9;
        let pos = d1 > 1e-9 || d2 > 1e-9 || d3 > 1e-9;
        !(neg && pos)
    }

    #[test]
    fn the_fan_that_clips_a_carriageway_at_a_junction_leaves_no_gap() {
        // La calzada cruza oblicua el borde del casco del cruce, con un vértice casi alineado
        // (el del abanico del 54,2 %: dos aristas casi seguidas). El recorte parte la calzada en
        // un abanico desde `v0`; fuera del casco no puede quedar ni un punto sin triángulo.
        let hull = vec![
            Point2::new(0.0, 0.0),
            Point2::new(10.0, 0.0),
            Point2::new(20.0, 0.05),
            Point2::new(20.0, 6.0),
            Point2::new(0.0, 6.0),
        ];
        let mut spec = platform(&hull);
        let quad = [
            vertex(4.0, -4.0),
            vertex(4.0, 8.0),
            vertex(12.0, 8.0),
            vertex(12.0, -4.0),
        ];
        let mut out = Vec::new();
        clip_tri_outside_platforms(
            [quad[0], quad[1], quad[2]],
            std::slice::from_mut(&mut spec),
            true,
            true,
            MeshMaterial::Asphalt,
            &mut out,
        );
        clip_tri_outside_platforms(
            [quad[0], quad[2], quad[3]],
            std::slice::from_mut(&mut spec),
            true,
            true,
            MeshMaterial::Asphalt,
            &mut out,
        );
        assert!(!out.is_empty(), "la calzada de fuera del casco tiene que quedar");

        let mut missing = Vec::new();
        let mut inside = 0usize;
        let step = 0.02;
        let mut z = -4.0;
        while z <= 8.0 {
            let mut x = 4.0;
            while x <= 12.0 {
                let p = Point2::new(x, z);
                if !point_in_hull(p, &hull, 0.0) && !covered(&out, p) {
                    missing.push(p);
                }
                if point_in_hull(p, &hull, -1e-6) && covered(&out, p) {
                    inside += 1;
                }
                x += step;
            }
            z += step;
        }
        assert!(
            missing.is_empty(),
            "{} puntos de la calzada se quedan sin triángulo fuera del casco, el primero en {:?}",
            missing.len(),
            missing.first()
        );
        assert_eq!(
            inside, 0,
            "el recorte deja {inside} puntos de calzada dentro del casco del cruce"
        );
    }
}
