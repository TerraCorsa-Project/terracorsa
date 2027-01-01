// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 TerraCorsa Contributors

//! Car parks and squares beside the road, paved as real drivable surfaces.
//!
//! OSM maps these as closed rings (`amenity=parking`, `place=square`, `area:highway=pedestrian`)
//! and the generator used to ignore them: the aerial photo showed the tarmac and the ground under
//! it was the terrain, which in a village sits at a different height from the street, so the area
//! read as a hole or a hump beside the carriageway. Here each ring within reach of the network
//! becomes a near-flat slab:
//!
//! - a vertex that lands on a carriageway takes the carriageway section height there, so there is
//!   no step against the kerb; every other vertex takes the terrain height;
//! - the top is relaxed until no edge of it climbs faster than [`MAX_SLAB_SLOPE`], so a slab on
//!   the flank of a hill is a ramp and not a copy of the hillside;
//! - it is drawn and driven as a physics mesh under the prefix its paving asks for (`1ROAD_` for
//!   asphalt and sett, `1GRAVEL_` for gravel, `1DIRT_` for dirt).
//!
//! The ground under it is held below by [`PavedAreaPlan::ground_ceiling_at`], which the terrain
//! pass applies the same way it applies a junction platform: that is what keeps the terrain from
//! poking through where the two disagree.

mod level;

use std::collections::{BTreeMap, BTreeSet};

use crate::cross_section::carriageway_offset;
use crate::mesh_gen::{GeneratedChunk, MeshData, Vertex};
use crate::surface::mesh::{triangulate, MeshConfig};
use crate::square::Squared;
use crate::surface::plan::SurfacePlan;
use crate::types::{
    closest_point_on_segment, MeshMaterial, PavedAreaInput, PavedAreaKind, Point2, RoadSurfaceType,
    SurfaceKind, TerrainSampler,
};

/// How far from a drivable road a car park or square still gets built (m).
///
/// The whole country is full of car parks; only the ones the track can reach are worth a mesh.
pub const PAVED_AREA_REACH_M: f64 = 60.0;

/// Steepest an edge of the slab may be, as a fraction (0.09 is a 9 % ramp).
const MAX_SLAB_SLOPE: f64 = 0.09;

/// How far from the asphalt edge the slab is still graded towards the road (m).
///
/// A village car park mapped a few metres off the carriageway would otherwise sit at the terrain
/// height of the bank beside the street: the hump the task is about. Within this band the slab
/// eases from the road surface to the ground, and its inner edge is pinned so the join can never
/// move.
const ROAD_BLEND_M: f64 = 8.0;

/// Vertices this close to the asphalt edge are pinned to the joined height: the slab cannot drift
/// away from the road it meets.
const ROAD_PIN_M: f64 = 3.5;

/// How far below the carriageway the slab sits where it meets it (m). Flush would z-fight with the
/// asphalt; a lip would catch the tyre.
const SLAB_JOIN_DROP_M: f64 = 0.02;

/// Clearance the ground keeps below the slab (m).
pub const SLAB_GROUND_CLEARANCE_M: f64 = 0.10;

/// How far outside the ring the ground is still held under the slab (m).
const GROUND_BLEND_M: f64 = 4.0;

/// How far from a slab's border a point still counts as standing on it (m). The core snaps its
/// vertices onto a grid of 1/128 m and splits the ring into pieces, so a border vertex can land a
/// few millimetres off the mapped ring; it still has to take the slab's height there.
const SLAB_BORDER_M: f64 = 0.35;

/// Gradient the ground climbs back at once it is outside the slab's ring (1:1, the cut or fill
/// slope of an ordinary embankment).
const GROUND_BACK_SLOPE: f64 = 1.0;

/// How far outside the ring the ground is still held flat under the slab's edge before it starts
/// climbing back (m). It is the coarsest step a terrain triangle near the border can span, so no
/// triangle interpolates between the tucked edge and the natural hillside across the paving.
const GROUND_HOLD_M: f64 = 2.5;

/// Interior grid of the slab (m): fine enough to follow a slope, coarse enough that a village car
/// park is a few dozen triangles.
const SLAB_GRID_M: f64 = 2.5;

/// Smallest slab worth building (m²): a mapped bicycle rack is not a car park.
///
/// One bay is about 2.4 m by 5 m, so a village lot of two or three spaces is a real slab and has
/// to be built: the floor sits at one bay, not at a supermarket row.
const MIN_SLAB_AREA_M2: f64 = 12.0;

/// Floor for a ring whose mapping states a `capacity`: an area somebody filled in says a car parks
/// there, and a single space on a terrace is still worth paving.
const MIN_MAPPED_SLAB_AREA_M2: f64 = 6.0;

/// Smallest and largest area one bay can occupy for the mapped capacity to be believed (m²).
const BAY_AREA_RANGE_M2: (f64, f64) = (14.0, 45.0);

/// Fewest bays worth painting a row of lines for.
const MIN_PAINTED_BAYS: u32 = 6;

/// How far from the route a paved area on a decorated street may stand (m).
///
/// A stage is meshed as a corridor around its route: the streets beside it are painted by the
/// landscape pass within [`ROUTE_DECOR_REACH_M`] of it, and a car park on one of them is part of
/// what the stage drives past. Beyond this it is somewhere else in the village.
pub const ROUTE_DECOR_REACH_M: f64 = 150.0;

/// The route of a stage, as a paved area asks whether it is within reach of it.
pub struct RouteBand<'a> {
    /// Samples of the route centreline, as the stage was solved.
    points: &'a [Point2],
}

impl<'a> RouteBand<'a> {
    /// The band around the centreline of a solved stage.
    pub fn new(route: &'a [Point2]) -> Self {
        Self { points: route }
    }

    /// Whether `p` stands within `radius` of the route.
    fn contains(&self, p: Point2, radius: f64) -> bool {
        self.points
            .windows(2)
            .any(|w| closest_point_on_segment(p, w[0], w[1]).0 <= radius)
            || self
                .points
                .last()
                .is_some_and(|last| p.dist(*last) <= radius)
    }
}

/// Depth of one painted bay (m): one car nose-in, plus the room to open its doors.
const BAY_DEPTH_M: f64 = 5.0;

/// A road of the generated network, as a slab needs it: the carriageway it can stand on.
#[derive(Debug, Clone, Copy)]
pub struct RoadSample {
    pub a: Point2,
    pub b: Point2,
    /// Height of the centreline at `a` and at `b`.
    pub ya: f64,
    pub yb: f64,
    /// Half the width of the asphalt.
    pub half_width: f64,
    pub bank_rad: f64,
    pub oneway: bool,
}

impl RoadSample {
    /// Height of the carriageway under `p` and its clearance from the asphalt edge, when `p` lies
    /// on the asphalt within `pad_m` of its edge.
    fn surface_under(&self, p: Point2, pad_m: f64) -> Option<(f64, f64)> {
        let (d, t, _) = closest_point_on_segment(p, self.a, self.b);
        let clearance = d - self.half_width;
        if clearance > pad_m {
            return None;
        }
        let center = self.a.lerp(self.b, t);
        let dir = (self.b - self.a).normalized();
        // Past the asphalt edge the cross-section is not continued outwards: a slab beside the
        // street meets the kerb line, not the point where the crown would have fallen to if the
        // road were wider. Extrapolating it sank the slab a few centimetres below the edge it is
        // supposed to be flush with.
        let lat = (p - center)
            .dot(dir.perp())
            .clamp(-self.half_width, self.half_width);
        let y = self.ya + (self.yb - self.ya) * t
            + carriageway_offset(self.bank_rad, self.oneway, lat);
        Some((y, clearance))
    }
}

/// Paving one kind of slab is drawn and driven as.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) struct SlabLook {
    prefix: &'static str,
    tag: &'static str,
    surface_kind: SurfaceKind,
    material: MeshMaterial,
}

/// The tag tells the looks apart, and orders the meshes of a tile.
impl Ord for SlabLook {
    fn cmp(&self, other: &Self) -> std::cmp::Ordering {
        self.tag.cmp(other.tag)
    }
}

impl PartialOrd for SlabLook {
    fn partial_cmp(&self, other: &Self) -> Option<std::cmp::Ordering> {
        Some(self.cmp(other))
    }
}

impl SlabLook {
    /// A mesh with nothing in it yet, called `rest` after the key of its surface.
    pub(crate) fn empty_mesh(&self, rest: &str) -> MeshData {
        let name = format!("{}_{rest}", self.prefix);
        MeshData::new(name, self.tag, self.surface_kind, self.material, true)
    }

    pub(crate) fn tag(&self) -> &'static str {
        self.tag
    }

    pub(crate) fn uv_tile_m(&self) -> f64 {
        f64::from(self.material.uv_tile_m()).max(0.5)
    }

    /// What a slab of `surface` and `kind` is paved with.
    ///
    /// A square is always stone: a plaza of asphalt is a car park. Setts are `1ROAD_` (they are
    /// driven on), gravel and dirt keep the loose-surface keys of the road network.
    fn of(surface: RoadSurfaceType, kind: PavedAreaKind) -> Self {
        match (surface, kind) {
            (RoadSurfaceType::Gravel, _) => Self {
                prefix: "1GRAVEL",
                tag: "gravel",
                surface_kind: SurfaceKind::Gravel,
                material: MeshMaterial::Gravel,
            },
            (RoadSurfaceType::Dirt | RoadSurfaceType::Sand, _) => Self {
                prefix: "1DIRT",
                tag: "dirt",
                surface_kind: SurfaceKind::Dirt,
                material: MeshMaterial::Dirt,
            },
            (RoadSurfaceType::Cobblestone, _)
            | (RoadSurfaceType::Asphalt, PavedAreaKind::Square) => Self {
                prefix: "1ROAD",
                tag: "paving",
                surface_kind: SurfaceKind::Road,
                material: MeshMaterial::Setts,
            },
            (RoadSurfaceType::Asphalt, PavedAreaKind::CarPark) => Self {
                prefix: "1ROAD",
                tag: "parking",
                surface_kind: SurfaceKind::Road,
                material: MeshMaterial::AsphaltWorn,
            },
            // A street outline is the tarmac between the kerbs: plain asphalt, and it must not
            // carry bay lines or be mistaken for a plaza.
            (RoadSurfaceType::Asphalt, PavedAreaKind::RoadOutline) => Self {
                prefix: "1ROAD",
                tag: "outline",
                surface_kind: SurfaceKind::Road,
                material: MeshMaterial::Asphalt,
            },
        }
    }
}

/// Cell of the index of the asphalt a slab is held under (m).
const UNDER_CELL_M: f64 = 8.0;
/// How far under the asphalt the slab goes where the two share a point (m).
const UNDER_DROP_M: f64 = 0.01;
/// Side of the pieces a slab triangle over the asphalt is split into (m).
const UNDER_STEP_M: f64 = 0.5;
/// Height difference past which a slab and the asphalt are two levels, not one surface (m).
const UNDER_REACH_M: f64 = 0.3;

/// Height of the triangle at `(x, z)`, or `None` outside it.
fn height_in_triangle(t: &[[f64; 3]; 3], x: f64, z: f64) -> Option<f64> {
    let [a, b, c] = *t;
    let q = (b[2] - c[2]) * (a[0] - c[0]) + (c[0] - b[0]) * (a[2] - c[2]);
    if q.abs() < 1e-9 {
        return None;
    }
    let u = ((b[2] - c[2]) * (x - c[0]) + (c[0] - b[0]) * (z - c[2])) / q;
    let v = ((c[2] - a[2]) * (x - c[0]) + (a[0] - c[0]) * (z - c[2])) / q;
    let w = 1.0 - u - v;
    (u > -1e-4 && v > -1e-4 && w > -1e-4).then(|| u * a[1] + v * b[1] + w * c[1])
}

/// Holds every mesh `held` names under the meshes whose names start with one of `cover`: what
/// the cover hides is not drawn, and the rest goes just under it where the two meet.
pub fn hold_under(chunks: &mut [GeneratedChunk], cover: &[&str], held: &dyn Fn(&str) -> bool) {
    let cell = |v: f64| (v / UNDER_CELL_M).floor() as i64;
    let mut index: BTreeMap<(i64, i64), Vec<[[f64; 3]; 3]>> = BTreeMap::new();
    for mesh in chunks.iter().flat_map(|c| &c.meshes) {
        if !cover.iter().any(|p| mesh.name.starts_with(p)) {
            continue;
        }
        for t in mesh.indices.chunks_exact(3) {
            let tri = [0, 1, 2].map(|k| mesh.vertices[t[k] as usize].pos.map(f64::from));
            let range = |a: usize| {
                let lo = tri.iter().map(|p| p[a]).fold(f64::INFINITY, f64::min);
                let hi = tri.iter().map(|p| p[a]).fold(f64::NEG_INFINITY, f64::max);
                cell(lo)..=cell(hi)
            };
            for cx in range(0) {
                for cz in range(2) {
                    index.entry((cx, cz)).or_default().push(tri);
                }
            }
        }
    }
    let cover_at = |x: f64, z: f64, y: f64| {
        index
            .get(&(cell(x), cell(z)))?
            .iter()
            .filter_map(|t| height_in_triangle(t, x, z))
            .filter(|top| (top - y).abs() <= UNDER_REACH_M)
            .reduce(f64::max)
    };
    for mesh in chunks.iter_mut().flat_map(|c| &mut c.meshes) {
        if held(&mesh.name) {
            clip_under_asphalt(mesh, &cover_at);
        }
    }
}

/// Cuts away the part of a slab that lies well inside the asphalt, and holds the rest under it.
///
/// Every triangle that reaches over the asphalt is split into pieces of [`UNDER_STEP_M`]: a piece
/// with its three corners over the road is not drawn, the road covers it, and a corner of the
/// others that stands over the road goes just under it, so the slab meets the kerb line flush.
/// `road_at(x, z, y)` is the asphalt at that point on the level of `y`.
fn clip_under_asphalt(mesh: &mut MeshData, road_at: &dyn Fn(f64, f64, f64) -> Option<f64>) {
    let indices = std::mem::take(&mut mesh.indices);
    for t in indices.chunks_exact(3) {
        let tri = [0, 1, 2].map(|k| mesh.vertices[t[k] as usize]);
        let longest = (0..3)
            .map(|k| {
                let (a, b) = (tri[k].pos, tri[(k + 1) % 3].pos);
                f64::from((a[0] - b[0]).squared() + (a[2] - b[2]).squared()).sqrt()
            })
            .fold(0.0, f64::max);
        let n = (longest / UNDER_STEP_M).ceil().clamp(1.0, 64.0) as u32;
        // The corner `i` steps towards the first vertex and `j` towards the second.
        let at = |i: u32, j: u32| {
            let (u, v) = (i as f32 / n as f32, j as f32 / n as f32);
            let w = 1.0 - u - v;
            let mix = |a: f32, b: f32, c: f32| a * u + b * v + c * w;
            let mut p = Vertex {
                pos: std::array::from_fn(|a| mix(tri[0].pos[a], tri[1].pos[a], tri[2].pos[a])),
                normal: std::array::from_fn(|a| {
                    mix(tri[0].normal[a], tri[1].normal[a], tri[2].normal[a])
                }),
                uv: std::array::from_fn(|a| mix(tri[0].uv[a], tri[1].uv[a], tri[2].uv[a])),
            };
            let road = road_at(f64::from(p.pos[0]), f64::from(p.pos[2]), f64::from(p.pos[1]));
            if let Some(road) = road {
                p.pos[1] = p.pos[1].min((road - UNDER_DROP_M) as f32);
            }
            (p, road.is_some())
        };
        let grid: Vec<Vec<(Vertex, bool)>> =
            (0..=n).map(|i| (0..=n - i).map(|j| at(i, j)).collect()).collect();
        if !grid.iter().flatten().any(|(_, over)| *over) {
            mesh.indices.extend_from_slice(t);
            continue;
        }
        let base = mesh.vertices.len() as u32;
        let mut row_start = Vec::with_capacity(grid.len());
        for row in &grid {
            row_start.push(mesh.vertices.len() as u32 - base);
            mesh.vertices.extend(row.iter().map(|(p, _)| *p));
        }
        let mut piece = |c: [(u32, u32); 3]| {
            if c.iter().any(|&(i, j)| !grid[i as usize][j as usize].1) {
                mesh.indices
                    .extend(c.map(|(i, j)| base + row_start[i as usize] + j));
            }
        };
        // `u` and `v` are the first two barycentric weights, so these turn as the triangle does.
        for i in 0..n {
            for j in 0..n - i {
                piece([(i + 1, j), (i, j + 1), (i, j)]);
                if i + j + 1 < n {
                    piece([(i + 1, j), (i + 1, j + 1), (i, j + 1)]);
                }
            }
        }
    }
}

/// One paved slab, its top solved.
#[derive(Clone)]
struct Slab {
    id: i64,
    /// The mapped ring, without its closing point repeated.
    ring: Vec<Point2>,
    bbox: [f64; 4],
    kind: PavedAreaKind,
    capacity: Option<u32>,
    look: SlabLook,
    vertices: Vec<Point2>,
    heights: Vec<f64>,
    tris: Vec<[u32; 3]>,
    tri_index: TriIndex,
    /// The edges of its border, as pairs of vertices.
    rim: Vec<[u32; 2]>,
}

/// The edges a single triangle has, in order.
fn rim_of(tris: &[[u32; 3]]) -> Vec<[u32; 2]> {
    let mut edges: BTreeMap<[u32; 2], u32> = BTreeMap::new();
    for t in tris {
        for k in 0..3 {
            let (a, b) = (t[k], t[(k + 1) % 3]);
            *edges.entry([a.min(b), a.max(b)]).or_default() += 1;
        }
    }
    edges.into_iter().filter(|(_, n)| *n == 1).map(|(e, _)| e).collect()
}

/// Triangles of a slab bucketed in plan, so asking the height of a point does not scan them all.
#[derive(Clone, Default)]
struct TriIndex {
    /// Index of the triangles whose bounding box overlaps each cell.
    cells: std::collections::HashMap<(i32, i32), Vec<u32>>,
}

impl TriIndex {
    fn build(tris: &[[u32; 3]], vertices: &[Point2]) -> Self {
        let mut cells: std::collections::HashMap<(i32, i32), Vec<u32>> = Default::default();
        for (t, tri) in tris.iter().enumerate() {
            let (a, b, c) = (
                vertices[tri[0] as usize],
                vertices[tri[1] as usize],
                vertices[tri[2] as usize],
            );
            let x0 = a.x.min(b.x).min(c.x);
            let x1 = a.x.max(b.x).max(c.x);
            let z0 = a.z.min(b.z).min(c.z);
            let z1 = a.z.max(b.z).max(c.z);
            for cx in (x0 / SLAB_INDEX_CELL_M).floor() as i32..=(x1 / SLAB_INDEX_CELL_M).floor() as i32
            {
                for cz in (z0 / SLAB_INDEX_CELL_M).floor() as i32
                    ..=(z1 / SLAB_INDEX_CELL_M).floor() as i32
                {
                    cells.entry((cx, cz)).or_default().push(t as u32);
                }
            }
        }
        Self { cells }
    }

    /// The triangles that may hold `p`. Empty outside every triangle's box.
    fn candidates(&self, p: Point2) -> &[u32] {
        let key = (
            (p.x / SLAB_INDEX_CELL_M).floor() as i32,
            (p.z / SLAB_INDEX_CELL_M).floor() as i32,
        );
        self.cells.get(&key).map_or(&[], |list| list.as_slice())
    }
}

/// The car parks and squares of the scene, with the top of each one solved.
///
/// `Clone` so the scene can carry a copy: the pipeline rebuilds the ground after generation
/// (the surface core), and that pass has to hold the same ground under the same paving.
#[derive(Clone)]
pub struct PavedAreaPlan {
    slabs: Vec<Slab>,
}

impl PavedAreaPlan {
    /// Keeps the areas within [`PAVED_AREA_REACH_M`] of the roads and solves the top of each one.
    pub fn build(
        areas: &[PavedAreaInput],
        roads: &[RoadSample],
        terrain: &dyn TerrainSampler,
    ) -> Self {
        Self::build_with_network(areas, roads, &[], None, terrain)
    }

    /// The same, but the areas can also reach a street that is not a drawn carriageway.
    ///
    /// In a rally stage or a circuit only the corridor is meshed as road: the village streets
    /// beside it, and the ones the corridor merely crosses, are painted by the landscape pass as
    /// decoration, so they are not among `roads`. A car park or a square on one of those streets
    /// is still a car park of the scene (it is what the aerial photo shows and what the track
    /// drives past), but asking only the drawn carriageways put it 80 m from anything and every
    /// one of them was dropped. Such an area reaches along the whole drivable `network`, the same
    /// street graph the decoration is drawn from, and only where `route` says so: the areas stay
    /// inside the corridor the stage is built for, or the ones 200 m out would all come in.
    pub fn build_with_network(
        areas: &[PavedAreaInput],
        roads: &[RoadSample],
        network: &[RoadSample],
        route: Option<&RouteBand<'_>>,
        terrain: &dyn TerrainSampler,
    ) -> Self {
        let mut slabs: Vec<Slab> = areas
            .iter()
            .filter_map(|area| solve_slab(area, roads, network, route, terrain))
            .collect();
        // In OSM id order, so the meshes come out the same on every build.
        slabs.sort_by_key(|slab| slab.id);
        Self { slabs }
    }

    /// How many slabs were kept.
    pub fn len(&self) -> usize {
        self.slabs.len()
    }

    /// Total paved area, in m², and how many of them are car parks.
    pub fn summary(&self) -> (usize, usize, f64) {
        let parks = self
            .slabs
            .iter()
            .filter(|s| s.kind == PavedAreaKind::CarPark)
            .count();
        (self.slabs.len(), parks, self.area_m2())
    }

    /// Total paved area, in m².
    pub fn area_m2(&self) -> f64 {
        self.slabs.iter().map(|s| ring_area(&s.ring)).sum()
    }

    /// The meshes of every slab, and the bay lines of the car parks that deserve them.
    pub fn meshes(&self) -> Vec<MeshData> {
        let mut out = Vec::new();
        for slab in &self.slabs {
            let surface = slab.surface_mesh();
            if !surface.indices.is_empty() {
                out.push(surface);
            }
            if let Some(bays) = slab.bay_lines() {
                out.push(bays);
            }
        }
        out
    }

    /// Whether any slab reaches into `[x0, z0, x1, z1]` with `pad_m` of slack.
    pub fn touches(&self, x0: f64, z0: f64, x1: f64, z1: f64, pad_m: f64) -> bool {
        self.slabs.iter().any(|slab| {
            slab.bbox[0] - pad_m <= x1
                && slab.bbox[2] + pad_m >= x0
                && slab.bbox[1] - pad_m <= z1
                && slab.bbox[3] + pad_m >= z0
        })
    }

    /// Ground meshes of the scene held below the slabs.
    ///
    /// The terrain pass already stamps its tiles down, but a verge strip along the road is built
    /// from the road's own cross-section and a slope or rock face from the hillside, and neither
    /// knows about the slab: on a village park cut into the bank they climb straight through it.
    /// Any vertex of theirs that would show above a slab is sunk under it, the same way
    /// `clip_terrain_tile_over_route` sinks the ground where it crosses the carriageway.
    pub fn sink_ground(&self, chunk_map: &mut BTreeMap<(i32, i32), Vec<MeshData>>) {
        if self.slabs.is_empty() {
            return;
        }
        for meshes in chunk_map.values_mut() {
            self.sink_meshes(meshes);
        }
    }

    /// The same, over the chunks of a finished scene.
    ///
    /// The surface core rebuilds the ground of every tile after the generator ran, so on a build
    /// with the core on (the default) the meshes the generator sunk no longer exist: the ground
    /// that has to be held down is the core's, and it is sunk here.
    pub fn sink_ground_in_scene(&self, chunks: &mut [GeneratedChunk]) {
        if self.slabs.is_empty() {
            return;
        }
        for chunk in chunks {
            self.sink_meshes(&mut chunk.meshes);
        }
    }

    /// Puts the parts of a slab that lie over the asphalt of the surface core just under it.
    ///
    /// A mapped car park often reaches into the carriageway, and its slab is solved against the
    /// generator's own profile of the road, not against the surface the core lays: wherever the
    /// two differ the slab stands proud inside the lane, a lip under one wheel. The carriageway
    /// rules, so the slab goes under it.
    pub fn sink_slabs_under_asphalt(&self, chunks: &mut [GeneratedChunk]) {
        let names: BTreeSet<String> = self
            .slabs
            .iter()
            .flat_map(|s| [s.surface_mesh().name, format!("bays_parking_{}", s.id)])
            .collect();
        if !names.is_empty() {
            hold_under(chunks, &["1ROAD_core_asphalt"], &|name| names.contains(name));
        }
    }

    fn sink_meshes(&self, meshes: &mut [MeshData]) {
        for mesh in meshes.iter_mut() {
            if !is_ground_mesh(&mesh.name) {
                continue;
            }
            for v in &mut mesh.vertices {
                let x = f64::from(v.pos[0]);
                let z = f64::from(v.pos[2]);
                let Some(ceiling) = self.ground_ceiling_at(x, z) else {
                    continue;
                };
                if f64::from(v.pos[1]) > ceiling {
                    v.pos[1] = ceiling as f32;
                }
            }
        }
    }

    /// The rings of the slabs, cut the way the surface core takes shapes: each one a ring of the
    /// plan, outer rings counter-clockwise with their holes clockwise.
    ///
    /// A slab inside another one is laid on top of it, so its ring is a hole of the outer slab:
    /// the two do not overlap, and the core cuts one hole per patch of paving.
    pub fn plan_shapes(&self) -> Vec<Vec<Vec<[f64; 2]>>> {
        let rings: Vec<Vec<Point2>> = self
            .slabs
            .iter()
            .filter(|slab| slab.ring.len() >= 3)
            .map(|slab| slab.ring.clone())
            .collect();
        rings
            .iter()
            .enumerate()
            .map(|(i, ring)| {
                let mut outer: Vec<[f64; 2]> = ring.iter().map(|p| [p.x, p.z]).collect();
                if signed_area(ring) < 0.0 {
                    outer.reverse();
                }
                let mut shape = vec![outer];
                for (j, other) in rings.iter().enumerate() {
                    if i == j || !ring_contains_ring(other, ring) {
                        continue;
                    }
                    // A hole turns the other way round from the outer ring.
                    let mut hole: Vec<[f64; 2]> = other.iter().map(|p| [p.x, p.z]).collect();
                    if signed_area(other) > 0.0 {
                        hole.reverse();
                    }
                    shape.push(hole);
                }
                shape
            })
            .collect()
    }

    /// Height of the slab's border at `(x, z)`, when the point lies on it.
    ///
    /// The core gives its ground vertices on a slab's ring this height, so the ground and the
    /// paving share the border instead of one standing a step above the other. `None` away from
    /// every ring.
    pub fn border_height(&self, x: f64, z: f64) -> Option<(f64, f64)> {
        let p = Point2::new(x, z);
        let mut best: Option<(f64, f64)> = None;
        for slab in &self.slabs {
            if x < slab.bbox[0] - SLAB_BORDER_M
                || x > slab.bbox[2] + SLAB_BORDER_M
                || z < slab.bbox[1] - SLAB_BORDER_M
                || z > slab.bbox[3] + SLAB_BORDER_M
            {
                continue;
            }
            let d = ring_border_distance(p, &slab.ring);
            if d > SLAB_BORDER_M {
                continue;
            }
            let y = slab.height_at(p);
            if best.is_none_or(|(_, d0)| d < d0) {
                best = Some((y, d));
            }
        }
        best
    }

    /// Highest the ground may be at `(x, z)` so it never pokes through a slab, and how far
    /// outside the slab's ring the point lies. `None` when no slab is near.
    ///
    /// Where two slabs overlap (a square mapped inside a car park), the ground has to stay under
    /// the lower of the two, or it would show through the one it can reach.
    pub fn ground_ceiling_with_ring_distance(&self, x: f64, z: f64) -> Option<(f64, f64)> {
        let p = Point2::new(x, z);
        let mut best: Option<(f64, f64)> = None;
        for slab in &self.slabs {
            if x < slab.bbox[0] - GROUND_BLEND_M
                || x > slab.bbox[2] + GROUND_BLEND_M
                || z < slab.bbox[1] - GROUND_BLEND_M
                || z > slab.bbox[3] + GROUND_BLEND_M
            {
                continue;
            }
            let outside = ring_outside_distance(p, &slab.ring);
            if outside > GROUND_BLEND_M {
                continue;
            }
            // Just outside the slab the ground stays tucked under its edge, so a terrain or verge
            // triangle that straddles the border cannot interpolate above the paving; only past
            // `GROUND_HOLD_M` does it climb back at the cut slope. Climbing from the border itself
            // left a lip along every edge the grid could see through.
            let climb = (outside - GROUND_HOLD_M).max(0.0) * GROUND_BACK_SLOPE;
            let ceiling = slab.height_at(p) - SLAB_GROUND_CLEARANCE_M + climb;
            best = match best {
                None => Some((ceiling, outside)),
                Some((c0, d0)) if ceiling < c0 || (ceiling == c0 && outside < d0) => {
                    Some((ceiling, outside))
                }
                some => some,
            };
        }
        best
    }

    /// Height of the paved slab under `(x, z)`, and how far outside its ring that point is.
    ///
    /// Inside the ring the answer is the slab's own top; up to `pad_m` outside it, the top at the
    /// nearest border vertex, so the ground can be graded towards it.
    pub fn surface_at(&self, x: f64, z: f64, pad_m: f64) -> Option<(f64, f64)> {
        let p = Point2::new(x, z);
        let mut best: Option<(f64, f64)> = None;
        for slab in &self.slabs {
            if x < slab.bbox[0] - pad_m
                || x > slab.bbox[2] + pad_m
                || z < slab.bbox[1] - pad_m
                || z > slab.bbox[3] + pad_m
            {
                continue;
            }
            let outside = ring_outside_distance(p, &slab.ring);
            if outside > pad_m {
                continue;
            }
            let y = slab.height_at(p);
            best = match best {
                None => Some((y, outside)),
                Some((_, d0)) if outside < d0 => Some((y, outside)),
                some => some,
            };
        }
        best
    }

    /// Highest the ground may be at `(x, z)` so it never pokes through a slab.
    ///
    /// `None` when no slab is near: the terrain is free there.
    pub fn ground_ceiling_at(&self, x: f64, z: f64) -> Option<f64> {
        self.ground_ceiling_with_ring_distance(x, z)
            .map(|(ceiling, _)| ceiling)
    }

    /// [`Self::ground_ceiling_at`] measured against a point that stands on the slab's border
    /// instead of beside it.
    ///
    /// The core meshes the ground with the rings as borders, so a vertex on a ring is on the slab
    /// at its own height, and only a vertex past it is held down from a distance: this answers
    /// `None` for the first kind and the held-down height for the second.
    pub fn ground_ceiling_beside_ring(&self, x: f64, z: f64) -> Option<f64> {
        let (ceiling, outside) = self.ground_ceiling_with_ring_distance(x, z)?;
        // Points on the ring itself are the slab's, not the ground's.
        (outside > SLAB_BORDER_M).then_some(ceiling)
    }
}

/// Whether a mesh is loose ground of the road corridor: the surfaces the terrain pass builds and
/// the verge, ditch and cliff faces it builds from the road's own cross-section. A paved slab is
/// never one of them, so sinking these never touches the paving itself.
fn is_ground_mesh(name: &str) -> bool {
    name.starts_with("1GRASS_")
        || name.starts_with("1GRAVEL_drain_")
        || name.starts_with("1GRAVEL_shoulder_")
        || name.starts_with("1GRAVEL_tile_")
}

/// Solves one mapped area into a slab, or `None` when it is too far, too small or degenerate.
///
/// The area reaches the scene when it stands beside a drawn carriageway of `roads` or, for the
/// streets the corridor only decorates, when it stands beside a road of `network` that is itself
/// within [`ROUTE_DECOR_REACH_M`] of `route`. Its top is still solved against `roads`: those are
/// the carriageways the terrain is stamped from, and the only ones a slab can join flush.
fn solve_slab(
    area: &PavedAreaInput,
    roads: &[RoadSample],
    network: &[RoadSample],
    route: Option<&RouteBand<'_>>,
    terrain: &dyn TerrainSampler,
) -> Option<Slab> {
    let ring = closed_ring(&area.polygon);
    let floor = if area.capacity.is_some() {
        MIN_MAPPED_SLAB_AREA_M2
    } else {
        MIN_SLAB_AREA_M2
    };
    if ring.len() < 3 || ring_area(&ring) < floor {
        return None;
    }
    let bbox = ring_bbox(&ring);
    if !near_road(&ring, &bbox, roads, PAVED_AREA_REACH_M)
        && !reaches_decorated_street(&ring, &bbox, network, route)
    {
        return None;
    }
    let (vertices, tris) = slab_mesh(&ring, floor)?;
    let heights = solve_heights(&vertices, &tris, roads, terrain);
    let tri_index = TriIndex::build(&tris, &vertices);
    Some(Slab {
        rim: rim_of(&tris),
        id: area.id,
        bbox: ring_bbox(&vertices),
        look: SlabLook::of(area.surface, area.kind),
        kind: area.kind,
        capacity: area.capacity,
        ring,
        vertices,
        heights,
        tris,
        tri_index,
    })
}

/// The triangulated top of `ring`: the ring plus an interior grid, cut by the same triangulator
/// the surface core uses.
fn slab_mesh(ring: &[Point2], floor_m2: f64) -> Option<(Vec<Point2>, Vec<[u32; 3]>)> {
    let mut outer: Vec<[f64; 2]> = ring.iter().map(|p| [p.x, p.z]).collect();
    // Outer rings are counter-clockwise in plan.
    if signed_area(ring) < 0.0 {
        outer.reverse();
    }
    let shape = vec![outer];
    let plan = SurfacePlan {
        carriageway: vec![shape],
        ..SurfacePlan::default()
    };
    let bbox = ring_bbox(ring);
    let margin = 1.0;
    let mesh = triangulate(
        &plan,
        [bbox[0] - margin, bbox[1] - margin, bbox[2] + margin, bbox[3] + margin],
        &MeshConfig {
            ground_spacing_m: SLAB_GRID_M,
            // A car park is one flat slab of paving: the graded ground is for the terrain.
            ground_bands: Vec::new(),
            ..MeshConfig::default()
        },
    );
    let keep: Vec<usize> = (0..mesh.triangles.len())
        .filter(|&t| mesh.classes[t].is_some())
        .collect();
    if keep.is_empty() {
        return None;
    }
    // Only the vertices the slab's own triangles touch survive.
    let mut remap: Vec<u32> = vec![u32::MAX; mesh.vertices.len()];
    let mut vertices = Vec::new();
    let mut tris = Vec::with_capacity(keep.len());
    for t in keep {
        let mut tri = [0u32; 3];
        for (slot, &v) in tri.iter_mut().zip(mesh.triangles[t].iter()) {
            let idx = v as usize;
            *slot = if remap[idx] == u32::MAX {
                let new = vertices.len() as u32;
                remap[idx] = new;
                vertices.push(Point2::new(mesh.vertices[idx][0], mesh.vertices[idx][1]));
                new
            } else {
                remap[idx]
            };
        }
        tris.push(tri);
    }
    let area: f64 = tris
        .iter()
        .map(|t| {
            let (a, b, c) = (
                vertices[t[0] as usize],
                vertices[t[1] as usize],
                vertices[t[2] as usize],
            );
            ((b.x - a.x) * (c.z - a.z) - (c.x - a.x) * (b.z - a.z)).abs() * 0.5
        })
        .sum();
    if area < floor_m2 {
        return None;
    }
    Some((vertices, tris))
}

/// Height of every vertex of the slab.
///
/// A vertex on or near a carriageway is eased from that carriageway's section height (less the
/// join drop) towards the terrain across [`ROAD_BLEND_M`], and pinned where it is close enough to
/// the asphalt that the join cannot move. The rest start at the terrain and are relaxed against
/// their neighbours until no edge of the slab climbs faster than [`MAX_SLAB_SLOPE`].
fn solve_heights(
    vertices: &[Point2],
    tris: &[[u32; 3]],
    roads: &[RoadSample],
    terrain: &dyn TerrainSampler,
) -> Vec<f64> {
    let mut heights = Vec::with_capacity(vertices.len());
    let mut pinned = Vec::with_capacity(vertices.len());
    for &p in vertices {
        let ground = terrain.sample_height(p.x, p.z);
        let nearest = roads
            .iter()
            .filter_map(|road| road.surface_under(p, ROAD_BLEND_M))
            .min_by(|a, b| a.1.total_cmp(&b.1));
        match nearest {
            Some((road_y, clearance)) => {
                // Pinned right up to `ROAD_PIN_M` from the asphalt edge, then eased to the ground:
                // the join with the street is flat before it starts climbing.
                let t = smoothstep(ROAD_PIN_M, ROAD_BLEND_M, clearance.max(0.0));
                heights.push((road_y - SLAB_JOIN_DROP_M) * (1.0 - t) + ground * t);
                pinned.push(clearance <= ROAD_PIN_M);
            }
            None => {
                heights.push(ground);
                pinned.push(false);
            }
        }
    }

    relax_heights(vertices, tris, &mut heights, &pinned, MAX_SLAB_SLOPE);
    heights
}

/// Smooths the heights that are not `pinned` until no edge of the slab climbs faster than `slope`.
fn relax_heights(
    vertices: &[Point2],
    tris: &[[u32; 3]],
    heights: &mut [f64],
    pinned: &[bool],
    slope: f64,
) {
    let mut adj: Vec<Vec<u32>> = vec![Vec::new(); vertices.len()];
    for tri in tris {
        for (i, &a) in tri.iter().enumerate() {
            for (k, &b) in tri.iter().enumerate() {
                if k == i {
                    continue;
                }
                if !adj[a as usize].contains(&b) {
                    adj[a as usize].push(b);
                }
                if !adj[b as usize].contains(&a) {
                    adj[b as usize].push(a);
                }
            }
        }
    }

    // The joined height at each vertex near the road is a hard ceiling as well as a floor: every
    // vertex stays within the slope cone of it, so the slab eases up from the street and can
    // never creep up to the bank the park sits against.
    let anchors: Vec<usize> = (0..vertices.len()).filter(|&i| pinned[i]).collect();
    // The height each anchor holds, fixed once: the cone is measured against it, not against a
    // value the relaxation goes on to move.
    let anchor_ys: Vec<f64> = anchors.iter().map(|&a| heights[a]).collect();

    // Gauss-Seidel with the cone as a clamp: each pass pulls a vertex towards the mean of its
    // neighbours but never outside what the gradient from a joined vertex allows.
    for _ in 0..REL_PASSES {
        let mut moved = false;
        for i in 0..vertices.len() {
            if pinned[i] || adj[i].is_empty() {
                continue;
            }
            let mean = adj[i]
                .iter()
                .map(|&j| heights[j as usize])
                .sum::<f64>()
                / adj[i].len() as f64;
            let relaxed = 0.5 * heights[i] + 0.5 * mean;
            let mut y = relaxed;
            for &j in &adj[i] {
                let reach = slope * vertices[i].dist(vertices[j as usize]);
                y = y.clamp(heights[j as usize] - reach, heights[j as usize] + reach);
            }
            if !anchors.is_empty() {
                let mut lo = f64::NEG_INFINITY;
                let mut hi = f64::INFINITY;
                for (k, &a) in anchors.iter().enumerate() {
                    let reach = slope * vertices[i].dist(vertices[a]);
                    lo = lo.max(anchor_ys[k] - reach);
                    hi = hi.min(anchor_ys[k] + reach);
                }
                y = y.clamp(lo, hi.max(lo));
            }
            if (y - heights[i]).abs() > 1e-4 {
                heights[i] = y;
                moved = true;
            }
        }
        if !moved {
            break;
        }
    }
}

/// Smooth Hermite step of `x` over `[edge0, edge1]`.
fn smoothstep(edge0: f64, edge1: f64, x: f64) -> f64 {
    let t = ((x - edge0) / (edge1 - edge0).max(1e-9)).clamp(0.0, 1.0);
    t * t * (3.0 - 2.0 * t)
}

/// Relaxation passes over the slab's interior.
const REL_PASSES: usize = 80;

/// Cell of the slab's triangle index (m). A slab is walked by the terrain pass once per ground
/// vertex, so the triangles are bucketed rather than scanned: a supermarket lot is thousands of
/// them and a linear scan per vertex dominated the mesh stage.
const SLAB_INDEX_CELL_M: f64 = 8.0;

impl Slab {
    /// Height of the slab's top at `p`: the plane of the triangle that holds it, or the nearest
    /// vertex outside.
    fn height_at(&self, p: Point2) -> f64 {
        for &t in self.tri_index.candidates(p).iter() {
            let tri = &self.tris[t as usize];
            let (a, b, c) = (
                self.vertices[tri[0] as usize],
                self.vertices[tri[1] as usize],
                self.vertices[tri[2] as usize],
            );
            let denom = (b.x - a.x) * (c.z - a.z) - (c.x - a.x) * (b.z - a.z);
            if denom.abs() <= 1e-9 {
                continue;
            }
            let w1 = ((p.x - a.x) * (c.z - a.z) - (c.x - a.x) * (p.z - a.z)) / denom;
            let w2 = ((b.x - a.x) * (p.z - a.z) - (p.x - a.x) * (b.z - a.z)) / denom;
            let w0 = 1.0 - w1 - w2;
            if w0 >= -1e-6 && w1 >= -1e-6 && w2 >= -1e-6 {
                return self.heights[tri[0] as usize] * w0
                    + self.heights[tri[1] as usize] * w1
                    + self.heights[tri[2] as usize] * w2;
            }
        }
        // Outside, or a rounding off its border: the height of the nearest point of the border. The
        // nearest vertex can be metres along it, and on a slab that leans that was a step.
        let mut best = f64::INFINITY;
        let mut y = self.heights.first().copied().unwrap_or(0.0);
        for &[a, b] in &self.rim {
            let (pa, pb) = (self.vertices[a as usize], self.vertices[b as usize]);
            let edge = pb - pa;
            let t = ((p - pa).dot(edge) / edge.dot(edge).max(1e-12)).clamp(0.0, 1.0);
            let d = pa.lerp(pb, t).dist_sq(p);
            if d < best {
                best = d;
                let (ha, hb) = (self.heights[a as usize], self.heights[b as usize]);
                y = ha + (hb - ha) * t;
            }
        }
        y
    }

    /// The drivable slab itself.
    fn surface_mesh(&self) -> MeshData {
        let uv_tile = self.look.uv_tile_m();
        let mut mesh = self.look.empty_mesh(&format!("{}_{}", self.look.tag, self.id));
        for (i, p) in self.vertices.iter().enumerate() {
            mesh.vertices.push(Vertex {
                pos: [p.x as f32, self.heights[i] as f32, p.z as f32],
                normal: [0.0, 1.0, 0.0],
                uv: [(p.x / uv_tile) as f32, (p.z / uv_tile) as f32],
            });
        }
        // Smooth normals over the whole slab, so a ramp reads as one surface.
        let mut normals = vec![[0.0f32; 3]; self.vertices.len()];
        for tri in &self.tris {
            let n = triangle_normal(tri.map(|i| {
                let q = self.vertices[i as usize];
                [q.x as f32, self.heights[i as usize] as f32, q.z as f32]
            }));
            for &i in tri {
                for k in 0..3 {
                    normals[i as usize][k] += n[k];
                }
            }
        }
        for (v, n) in mesh.vertices.iter_mut().zip(normals) {
            let len = (n[0] * n[0] + n[1] * n[1] + n[2] * n[2]).sqrt();
            if len > 1e-6 && n[1] > 0.0 {
                v.normal = [n[0] / len, n[1] / len, n[2] / len];
            }
        }
        // The game culls back faces, so every triangle is wound towards the up normal the vertices
        // carry. The triangulator returns each triangle in the winding of its own plan shapes, so
        // some arrive reversed: emitted as they come, a share of the slab was invisible from above.
        for tri in &self.tris {
            let p = tri.map(|i| {
                let q = self.vertices[i as usize];
                [q.x as f32, self.heights[i as usize] as f32, q.z as f32]
            });
            let u = [p[1][0] - p[0][0], p[1][2] - p[0][2]];
            let v = [p[2][0] - p[0][0], p[2][2] - p[0][2]];
            // y of `(p1 - p0) x (p2 - p0)`, up to the sign that makes it the `y` component.
            let ny = u[1] * v[0] - u[0] * v[1];
            if ny >= 0.0 {
                mesh.indices.extend_from_slice(tri);
            } else {
                mesh.indices.extend_from_slice(&[tri[0], tri[2], tri[1]]);
            }
        }
        mesh
    }

    /// Bay lines of a car park whose mapping makes them obvious, if any.
    ///
    /// OSM gives the number of spaces and the ring gives the area: when the two agree on a
    /// believable size per space and the ring is a plain quadrilateral, a row of bays off the
    /// longest side is what the real car park looks like. Anything else stays a plain surface: a
    /// guessed row of lines over a heap of gravel is worse than no lines at all.
    fn bay_lines(&self) -> Option<MeshData> {
        if self.kind != PavedAreaKind::CarPark {
            return None;
        }
        let capacity = self.capacity?;
        if capacity < MIN_PAINTED_BAYS {
            return None;
        }
        let per_bay = ring_area(&self.ring) / f64::from(capacity);
        if per_bay < BAY_AREA_RANGE_M2.0 || per_bay > BAY_AREA_RANGE_M2.1 {
            return None;
        }
        // Only a plain four-sided car park has an unambiguous "longest side" to hang bays from.
        if !(4..=5).contains(&self.ring.len()) {
            return None;
        }
        let (a, b) = longest_edge(&self.ring)?;
        let edge = b - a;
        let len = edge.norm();
        if len < 6.0 {
            return None;
        }
        // How deep the park is across that edge. A bay is one car deep, so the lines only make
        // sense off an edge with a car's depth behind it, and a park far deeper than two rows is
        // not the plain rectangle the lines assume.
        let dir = Point2::new(edge.x / len, edge.z / len);
        let normal = Point2::new(-dir.z, dir.x);
        let across_edge = |p: Point2| (p - a).dot(normal);
        let min_across = self
            .ring
            .iter()
            .map(|&p| across_edge(p))
            .fold(f64::INFINITY, f64::min);
        let max_across = self
            .ring
            .iter()
            .map(|&p| across_edge(p))
            .fold(f64::NEG_INFINITY, f64::max);
        let depth = max_across - min_across;
        if !(BAY_DEPTH_M..=5.0 * BAY_DEPTH_M).contains(&depth) {
            return None;
        }
        // The bay lines stand on the side of the edge the ring is on.
        let side = if max_across.abs() >= min_across.abs() {
            1.0
        } else {
            -1.0
        };
        let inward = Point2::new(normal.x * side, normal.z * side);

        let bays = (len / 2.5).floor().clamp(1.0, f64::from(capacity)) as usize;
        let bay_w = len / bays as f64;
        const LIFT: f64 = 0.015;
        const LINE_HALF_W: f64 = 0.06;
        let mut mesh = MeshData::new(
            format!("bays_parking_{}", self.id),
            "markings",
            SurfaceKind::Road,
            MeshMaterial::Markings,
            false,
        );
        for k in 0..=bays {
            let t = k as f64 * bay_w;
            let base = Point2::new(a.x + dir.x * t, a.z + dir.z * t);
            let tip = Point2::new(base.x + inward.x * BAY_DEPTH_M, base.z + inward.z * BAY_DEPTH_M);
            let across = Point2::new(-inward.x, -inward.z).scale(LINE_HALF_W);
            let vertex = |p: Point2, side: f64, v: f32| -> Vertex {
                let q = Point2::new(p.x + across.x * side, p.z + across.z * side);
                Vertex {
                    pos: [q.x as f32, (self.height_at(q) + LIFT) as f32, q.z as f32],
                    normal: [0.0, 1.0, 0.0],
                    uv: [(p.x / MARKING_UV_TILE_M) as f32, v],
                }
            };
            mesh.push_quad(
                vertex(base, 1.0, MARKING_FRESH_V0),
                vertex(base, -1.0, MARKING_FRESH_V1),
                vertex(tip, -1.0, MARKING_FRESH_V1),
                vertex(tip, 1.0, MARKING_FRESH_V0),
            );
        }
        Some(mesh)
    }
}

/// One tile of the paint atlas, in world metres, for the bay lines.
const MARKING_UV_TILE_M: f64 = 8.0;
/// The fresh-paint band of `markings.png` (see the mesh generator's own constants).
const MARKING_FRESH_V0: f32 = 0.01;
const MARKING_FRESH_V1: f32 = 0.49;

fn longest_edge(ring: &[Point2]) -> Option<(Point2, Point2)> {
    let n = ring.len();
    let mut best: Option<(Point2, Point2, f64)> = None;
    for i in 0..n {
        let a = ring[i];
        let b = ring[(i + 1) % n];
        let len = a.dist(b);
        if best.is_none_or(|(_, _, l)| len > l) {
            best = Some((a, b, len));
        }
    }
    best.map(|(a, b, _)| (a, b))
}

fn triangle_normal(p: [[f32; 3]; 3]) -> [f32; 3] {
    let u = [p[1][0] - p[0][0], p[1][1] - p[0][1], p[1][2] - p[0][2]];
    let v = [p[2][0] - p[0][0], p[2][1] - p[0][1], p[2][2] - p[0][2]];
    let n = [
        u[1] * v[2] - u[2] * v[1],
        u[2] * v[0] - u[0] * v[2],
        u[0] * v[1] - u[1] * v[0],
    ];
    if n[1] < 0.0 {
        [-n[0], -n[1], -n[2]]
    } else {
        n
    }
}

/// The mapped ring without its closing point repeated.
fn closed_ring(polygon: &[Point2]) -> Vec<Point2> {
    let mut ring: Vec<Point2> = Vec::with_capacity(polygon.len());
    for p in polygon {
        if ring.last() != Some(p) {
            ring.push(*p);
        }
    }
    if ring.len() >= 2 && ring.first() == ring.last() {
        ring.pop();
    }
    ring
}

fn ring_bbox(ring: &[Point2]) -> [f64; 4] {
    let mut bbox = [f64::INFINITY, f64::INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY];
    for p in ring {
        bbox[0] = bbox[0].min(p.x);
        bbox[1] = bbox[1].min(p.z);
        bbox[2] = bbox[2].max(p.x);
        bbox[3] = bbox[3].max(p.z);
    }
    bbox
}

/// Area of the ring, positive.
fn ring_area(ring: &[Point2]) -> f64 {
    signed_area(ring).abs() * 0.5
}

/// Twice the signed area of the ring; positive when it turns counter-clockwise in plan.
fn signed_area(ring: &[Point2]) -> f64 {
    let n = ring.len();
    let mut twice = 0.0;
    for i in 0..n {
        let a = ring[i];
        let b = ring[(i + 1) % n];
        twice += a.x * b.z - b.x * a.z;
    }
    twice
}

fn ring_contains(x: f64, z: f64, ring: &[Point2]) -> bool {
    let n = ring.len();
    if n < 3 {
        return false;
    }
    let mut inside = false;
    let mut j = n - 1;
    for i in 0..n {
        let (xi, zi) = (ring[i].x, ring[i].z);
        let (xj, zj) = (ring[j].x, ring[j].z);
        if (zi > z) != (zj > z) {
            let x_cross = xi + (z - zi) * (xj - xi) / (zj - zi);
            if x < x_cross {
                inside = !inside;
            }
        }
        j = i;
    }
    inside
}

/// Distance from `p` to the nearest point of the ring's border.
fn ring_border_distance(p: Point2, ring: &[Point2]) -> f64 {
    let n = ring.len();
    let mut best = f64::INFINITY;
    for i in 0..n {
        let (d, _, _) = closest_point_on_segment(p, ring[i], ring[(i + 1) % n]);
        best = best.min(d);
    }
    best
}

/// Whether every vertex of `inner` lies inside `outer`: one mapped area on top of another.
fn ring_contains_ring(inner: &[Point2], outer: &[Point2]) -> bool {
    inner
        .iter()
        .all(|&p| ring_contains(p.x, p.z, outer))
}

/// How far outside the ring `p` lies (0 inside or on the border).
fn ring_outside_distance(p: Point2, ring: &[Point2]) -> f64 {
    if ring_contains(p.x, p.z, ring) {
        0.0
    } else {
        ring_border_distance(p, ring)
    }
}

/// Whether the ring stands on a street the corridor only decorates.
///
/// A stage meshes its own corridor as driven asphalt; every other street of the village is
/// painted by the landscape pass, drivable within [`ROUTE_DECOR_REACH_M`] of the route. A car park
/// or a square on one of those streets is still beside a street of the scene, so it is kept; one
/// that reaches no street near the route is somewhere else in the village and stays out.
fn reaches_decorated_street(
    ring: &[Point2],
    bbox: &[f64; 4],
    network: &[RoadSample],
    route: Option<&RouteBand<'_>>,
) -> bool {
    let Some(route) = route else {
        return false;
    };
    network.iter().any(|road| {
        near_road(ring, bbox, std::slice::from_ref(road), PAVED_AREA_REACH_M)
            && route.contains(road.a.lerp(road.b, 0.5), ROUTE_DECOR_REACH_M)
    })
}

/// Whether any part of the ring comes within `reach` of a road.
fn near_road(ring: &[Point2], bbox: &[f64; 4], roads: &[RoadSample], reach: f64) -> bool {
    for road in roads {
        let lo_x = road.a.x.min(road.b.x) - road.half_width - reach;
        let hi_x = road.a.x.max(road.b.x) + road.half_width + reach;
        let lo_z = road.a.z.min(road.b.z) - road.half_width - reach;
        let hi_z = road.a.z.max(road.b.z) + road.half_width + reach;
        if bbox[2] < lo_x || bbox[0] > hi_x || bbox[3] < lo_z || bbox[1] > hi_z {
            continue;
        }
        // The ring's vertices, and the midpoints of the road, cover both cases: a ring beside a
        // long road and a road beside a long ring.
        let ring_vertex_near = ring
            .iter()
            .any(|&p| closest_point_on_segment(p, road.a, road.b).0 <= road.half_width + reach);
        if ring_vertex_near {
            return true;
        }
        let mid = road.a.lerp(road.b, 0.5);
        if ring_outside_distance(mid, ring) <= reach {
            return true;
        }
    }
    false
}

#[cfg(test)]
mod clip_tests {
    use super::{clip_under_asphalt, MeshData, Vertex};
    use crate::types::{MeshMaterial, SurfaceKind};

    #[test]
    fn a_slab_that_reaches_into_the_lane_ends_at_the_asphalt() {
        let mut slab = MeshData::new(
            "1ROAD_parking_1".to_string(),
            "parking",
            SurfaceKind::Road,
            MeshMaterial::AsphaltWorn,
            true,
        );
        let at = |x: f32, z: f32| Vertex {
            pos: [x, 0.05, z],
            normal: [0.0, 1.0, 0.0],
            uv: [x, z],
        };
        slab.push_quad(at(0.0, 0.0), at(0.0, 4.0), at(6.0, 4.0), at(6.0, 0.0));
        // The lane covers everything west of x = 3, five centimetres under the slab.
        clip_under_asphalt(&mut slab, &|x, _, _| (x <= 3.0).then_some(0.0));
        assert!(!slab.indices.is_empty(), "the part off the road stays");
        for t in slab.indices.chunks_exact(3) {
            let p = [0, 1, 2].map(|k| slab.vertices[t[k] as usize].pos);
            assert!(p.iter().any(|v| v[0] > 3.0), "a piece inside the lane: {p:?}");
            for v in p {
                assert!(v[0] > 3.0 || v[1] < 0.0, "a corner over the road: {v:?}");
            }
        }
    }
}
