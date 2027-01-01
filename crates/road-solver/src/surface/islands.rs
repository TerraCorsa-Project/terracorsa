// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 TerraCorsa Contributors

//! Raised traffic islands.
//!
//! A small hole in the asphalt, closed all round by carriageways at one height, is a traffic
//! island: the middle of a roundabout, the triangle of a fork. Left to the ground it comes out as
//! a heap of earth. Here it becomes a flat island with a kerb: its points are rounded off, what the
//! rounding leaves over turns into asphalt (where the hatching goes), and the island is taken out
//! of every band of the plan so that no ground is meshed under it.

use std::collections::BTreeMap;

use i_overlay::core::fill_rule::FillRule;
use i_overlay::core::overlay_rule::OverlayRule;
use i_overlay::float::single::SingleFloatOverlay;
use i_overlay::mesh::float::outline::offset::OutlineOffset;
use i_overlay::mesh::float::style::{LineJoin, OutlineStyle};
use spade::{ConstrainedDelaunayTriangulation, Point2 as SpadePoint, Triangulation};

use super::gaps::Levels;
use super::plan::{
    arc_step, drop_collinear, ring_area, shape_area, shape_contains, PlanPoint, PlanWay, Ring,
    Shape, SurfacePlan,
};
use crate::square::Squared;
use crate::mesh_gen::{MeshData, Vertex};
use crate::types::{MeshMaterial, SurfaceKind};

/// Holes outside this range of areas (m2) are crumbs or blocks of the town, not islands.
const MIN_AREA_M2: f64 = 6.0;
const MAX_AREA_M2: f64 = 1500.0;
/// Radii (m) the points of an island are rounded with: the first that leaves something of it.
/// The widest one is only for the large islands of a big junction.
const NOSE_RADII_M: [f64; 4] = [3.0, 2.0, 1.0, 0.45];
const BIG_ISLAND_M2: f64 = 150.0;
/// A gap smaller than this (m2) is asphalt unless one-way carriageways split round it.
const SMALL_GAP_M2: f64 = 60.0;
/// Below this (m2) a hole is noise of the plan.
const MIN_GAP_M2: f64 = 0.2;
/// Part of the outline of a small hole that has to lie along one-way roads to stay an island: both
/// sides of it. A slip road on one side of a fork is not enough.
const ONE_WAY_SHARE: f64 = 0.6;
/// How near the roads round a hole must be to be asked for their height (m).
const LEVEL_REACH_M: f64 = 3.0;
/// Height of the kerb over the asphalt (m).
pub const KERB_HEIGHT_M: f64 = 0.13;
/// Where the island comes this near the centreline of the stage (m) its kerb is flush: the car
/// runs over that edge, and the stage takes no new bumps.
const STAGE_REACH_M: f64 = 3.0;
const FLUSH_M: f64 = 0.012;
/// How far under the carriageway the bed of an island lies (m).
const BED_DEPTH_M: f64 = 0.02;
/// How far the bed goes under the asphalt and the kerb round it (m).
const BED_REACH_M: f64 = 0.35;
/// What the rounding leaves over is an end of the island from twice this width on (m).
const SPLINTER_HALF_M: f64 = 0.06;
/// Longest edge of the bed (m): between two points the road may dip.
const BED_STEP_M: f64 = 2.0;
/// Width of the kerb stone seen from above (m).
const KERB_TOP_M: f64 = 0.18;
/// An island larger than this has grass in the middle (m2).
const GREEN_AREA_M2: f64 = 1000.0;
/// Verge of concrete kept round that grass (m).
const GREEN_RIM_M: f64 = 2.5;

/// One island of the plan.
#[derive(Debug, Clone)]
pub struct Island {
    /// The hole in the asphalt it stands in (counter-clockwise).
    pub hole: Ring,
    /// Its own outline, inside the hole (counter-clockwise).
    pub ring: Ring,
    /// The ends of the hole the island leaves in asphalt.
    pub noses: Vec<Shape>,
    /// Where the asphalt laid under those ends goes.
    bed: Vec<Shape>,
    /// Segments of the stage near the island.
    stage: Vec<[PlanPoint; 2]>,
}

impl Island {
    /// Height of the kerb at `p`.
    fn kerb_at(&self, p: PlanPoint) -> f64 {
        let near = self.stage.iter().any(|&[a, b]| {
            let (dx, dz) = (b[0] - a[0], b[1] - a[1]);
            let t = (((p[0] - a[0]) * dx + (p[1] - a[1]) * dz)
                / (dx.squared() + dz.squared()).max(1e-12))
            .clamp(0.0, 1.0);
            (p[0] - a[0] - dx * t).hypot(p[1] - a[1] - dz * t) < STAGE_REACH_M
        });
        if near {
            FLUSH_M
        } else {
            KERB_HEIGHT_M
        }
    }
}

fn ccw(ring: &[PlanPoint]) -> Ring {
    let mut r = ring.to_vec();
    if ring_area(&r) < 0.0 {
        r.reverse();
    }
    r
}

pub(super) fn offset(shapes: &[Shape], by: f64) -> Vec<Shape> {
    let style = OutlineStyle::new(by).line_join(LineJoin::Round(arc_step(by.abs())));
    drop_collinear(shapes.to_vec()).outline(&style)
}

fn overlay(a: &[Shape], b: &[Shape], rule: OverlayRule) -> Vec<Shape> {
    if a.is_empty() || b.is_empty() {
        return if matches!(rule, OverlayRule::Intersect) {
            Vec::new()
        } else {
            a.to_vec()
        };
    }
    a.to_vec().overlay(&b.to_vec(), rule, FillRule::NonZero)
}

/// Whether one-way carriageways run along the outline of `ring`: the split of a dual carriageway,
/// a slip road or the middle of a roundabout, where the island is really there.
fn splits_one_way_traffic(ring: &Ring, ways: &[PlanWay]) -> bool {
    let (mut along, mut total) = (0.0, 0.0);
    let n = ring.len();
    for i in 0..n {
        let (a, b) = (ring[i], ring[(i + 1) % n]);
        let len = (b[0] - a[0]).hypot(b[1] - a[1]);
        let mid = [(a[0] + b[0]) * 0.5, (a[1] + b[1]) * 0.5];
        total += len;
        let beside = ways.iter().filter(|w| w.oneway).any(|w| {
            let reach = w.carriageway_m * 0.5 + w.shoulder_m + 0.6;
            w.points.windows(2).any(|s| {
                let (dx, dz) = (s[1][0] - s[0][0], s[1][1] - s[0][1]);
                let t = (((mid[0] - s[0][0]) * dx + (mid[1] - s[0][1]) * dz)
                    / (dx.squared() + dz.squared()).max(1e-12))
                .clamp(0.0, 1.0);
                (mid[0] - s[0][0] - dx * t).hypot(mid[1] - s[0][1] - dz * t) < reach
            })
        });
        if beside {
            along += len;
        }
    }
    along > total * ONE_WAY_SHARE
}

/// Finds the traffic islands of `plan` and cuts them out of it. `buildings` are footprints: a hole
/// with one inside is a block of the town.
pub fn cut_traffic_islands(
    plan: &mut SurfacePlan,
    ways: &[PlanWay],
    buildings: &[Ring],
) -> Vec<Island> {
    let paved = overlay(&plan.carriageway, &plan.shoulder, OverlayRule::Union);
    let paved = if paved.is_empty() {
        return Vec::new();
    } else {
        paved
    };
    let levels = Levels::new(ways);
    let mut islands = Vec::new();
    let mut holes: Vec<Shape> = Vec::new();
    let mut rounded: Vec<Shape> = Vec::new();
    let mut gaps: Vec<Shape> = Vec::new();
    for hole in paved.iter().flat_map(|shape| shape.iter().skip(1)) {
        let area = ring_area(hole).abs();
        if !(MIN_GAP_M2..=MAX_AREA_M2).contains(&area) {
            continue;
        }
        let ring = ccw(hole);
        let hole_shape: Shape = vec![ring.clone()];
        let inside = |p: &PlanPoint| shape_contains(&hole_shape, *p);
        if buildings.iter().any(|b| b.iter().any(inside))
            || plan.deck.iter().any(|d| ring.iter().any(|p| shape_contains(d, *p)))
            || plan.paving.iter().any(|d| ring.iter().any(|p| shape_contains(d, *p)))
            || !levels.is_level(&ring, LEVEL_REACH_M)
        {
            continue;
        }
        // A small gap between two branches is asphalt: nobody builds an island there unless the
        // carriageways are split (dual carriageway, slip road, roundabout).
        if area < SMALL_GAP_M2 && !splits_one_way_traffic(&ring, ways) {
            gaps.push(hole_shape);
            continue;
        }
        if area < MIN_AREA_M2 {
            continue;
        }
        // Opening: in and out again, so the sharp ends go and the sides stay where they were.
        let whole = [hole_shape.clone()];
        let pieces = NOSE_RADII_M
            .iter()
            .filter(|&&r| r <= NOSE_RADII_M[1] || area >= BIG_ISLAND_M2)
            .map(|&r| {
                let opened = offset(&offset(&whole, -r), r);
                let mut opened = overlay(&opened, &whole, OverlayRule::Intersect);
                opened.retain(|piece| shape_area(piece) >= MIN_AREA_M2 * 0.5);
                opened
            })
            .find(|pieces| !pieces.is_empty());
        let Some(pieces) = pieces else {
            continue;
        };
        let outers: Vec<Ring> = pieces
            .iter()
            .filter_map(|piece| piece.first().map(|outer| ccw(outer)))
            .collect();
        let shapes: Vec<Shape> = outers.iter().map(|r| vec![r.clone()]).collect();
        let mut noses = overlay(&whole, &shapes, OverlayRule::Difference);
        // Along the straight sides the rounding only leaves splinters: nothing to pave there.
        let ends = offset(&offset(&noses, -SPLINTER_HALF_M), SPLINTER_HALF_M);
        let bed = offset(&ends, BED_REACH_M);
        noses.retain(|nose| shape_area(nose) >= 0.4);
        let stage: Vec<[PlanPoint; 2]> = ways
            .iter()
            .filter(|w| w.on_route)
            .flat_map(|w| w.points.windows(2).map(|s| [s[0], s[1]]))
            .filter(|s| ring.iter().any(|p| (p[0] - s[0][0]).hypot(p[1] - s[0][1]) < 60.0))
            .collect();
        for (i, outer) in outers.into_iter().enumerate() {
            islands.push(Island {
                stage: stage.clone(),
                hole: ring.clone(),
                ring: outer,
                noses: if i == 0 { noses.clone() } else { Vec::new() },
                bed: if i == 0 { bed.clone() } else { Vec::new() },
            });
        }
        rounded.extend(shapes);
        holes.push(hole_shape);
    }
    if !gaps.is_empty() {
        let pave = |shapes: &[Shape]| overlay(shapes, &gaps, OverlayRule::Difference);
        plan.shoulder = pave(&plan.shoulder);
        plan.sidewalk = pave(&plan.sidewalk);
        plan.path = pave(&plan.path);
        plan.verge = pave(&plan.verge);
        plan.carriageway = overlay(&plan.carriageway, &gaps, OverlayRule::Union);
    }
    if holes.is_empty() {
        return islands;
    }
    let cut = |shapes: &[Shape]| overlay(shapes, &holes, OverlayRule::Difference);
    plan.shoulder = cut(&plan.shoulder);
    plan.sidewalk = cut(&plan.sidewalk);
    plan.path = cut(&plan.path);
    plan.verge = cut(&plan.verge);
    // The ends the rounding took off are asphalt again.
    let noses = overlay(&holes, &rounded, OverlayRule::Difference);
    plan.carriageway = overlay(&plan.carriageway, &noses, OverlayRule::Union);
    // The island itself is a paved shape of the plan: the core keeps no triangle inside it.
    plan.paving.extend(rounded);
    islands
}

/// Heights of the vertices the core laid on the outline of the islands, gathered from its meshes.
struct RimIndex {
    cells: BTreeMap<(i64, i64), Vec<[f64; 3]>>,
}

const RIM_CELL_M: f64 = 4.0;

impl RimIndex {
    fn new<'a>(islands: &[Island], meshes: impl Iterator<Item = &'a MeshData>) -> Self {
        let cell = |v: f64| (v / RIM_CELL_M).floor() as i64;
        let mut wanted: BTreeMap<(i64, i64), Vec<[f64; 3]>> = BTreeMap::new();
        for island in islands {
            // All along the outline: a median has a hundred metres between two corners.
            for ring in [&island.ring, &island.hole] {
                for (i, a) in ring.iter().enumerate() {
                    let b = ring[(i + 1) % ring.len()];
                    let len = (b[0] - a[0]).hypot(b[1] - a[1]);
                    let pieces = (len / RIM_CELL_M).ceil().max(1.0) as usize;
                    for k in 0..pieces {
                        let t = k as f64 / pieces as f64;
                        let (x, z) = (a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t);
                        for cx in cell(x - RIM_CELL_M)..=cell(x + RIM_CELL_M) {
                            for cz in cell(z - RIM_CELL_M)..=cell(z + RIM_CELL_M) {
                                wanted.entry((cx, cz)).or_default();
                            }
                        }
                    }
                }
            }
        }
        for mesh in meshes {
            for v in &mesh.vertices {
                let p = v.pos.map(f64::from);
                if let Some(list) = wanted.get_mut(&(cell(p[0]), cell(p[2]))) {
                    list.push(p);
                }
            }
        }
        Self { cells: wanted }
    }

    /// The vertices lying on the edge `a`-`b`, as `(fraction along it, height)`.
    fn on_edge(&self, a: PlanPoint, b: PlanPoint) -> Vec<(f64, f64)> {
        let cell = |v: f64| (v / RIM_CELL_M).floor() as i64;
        let (dx, dz) = (b[0] - a[0], b[1] - a[1]);
        let len2 = (dx.squared() + dz.squared()).max(1e-12);
        let mut found = Vec::new();
        for cx in cell(a[0].min(b[0]) - 0.1)..=cell(a[0].max(b[0]) + 0.1) {
            for cz in cell(a[1].min(b[1]) - 0.1)..=cell(a[1].max(b[1]) + 0.1) {
                for p in self.cells.get(&(cx, cz)).into_iter().flatten() {
                    let t = ((p[0] - a[0]) * dx + (p[2] - a[1]) * dz) / len2;
                    if !(-1e-4..=1.0 + 1e-4).contains(&t) {
                        continue;
                    }
                    let off = (p[0] - a[0] - dx * t).hypot(p[2] - a[1] - dz * t);
                    if off < 0.03 {
                        found.push((t.clamp(0.0, 1.0), p[1]));
                    }
                }
            }
        }
        found.sort_by(|x, y| x.0.total_cmp(&y.0).then(y.1.total_cmp(&x.1)));
        found.dedup_by(|x, y| (x.0 - y.0).abs() * len2.sqrt() < 0.02);
        found
    }

    /// Height of the nearest vertex round `p`.
    fn near(&self, p: PlanPoint) -> Option<f64> {
        let cell = |v: f64| (v / RIM_CELL_M).floor() as i64;
        let mut best: Option<(f64, f64)> = None;
        for cx in cell(p[0]) - 1..=cell(p[0]) + 1 {
            for cz in cell(p[1]) - 1..=cell(p[1]) + 1 {
                for q in self.cells.get(&(cx, cz)).into_iter().flatten() {
                    let d = (q[0] - p[0]).squared() + (q[2] - p[1]).squared();
                    if best.is_none_or(|(b, _)| d < b) {
                        best = Some((d, q[1]));
                    }
                }
            }
        }
        best.map(|(_, y)| y)
    }
}

/// The outline of an island with a height at every point: its own vertices and every vertex the
/// core put on its edges, so the kerb and the asphalt share them.
fn rim(ring: &Ring, index: &RimIndex) -> Option<Vec<[f64; 3]>> {
    let mut out: Vec<[f64; 3]> = Vec::new();
    let n = ring.len();
    for i in 0..n {
        let (a, b) = (ring[i], ring[(i + 1) % n]);
        let on = index.on_edge(a, b);
        let at = |t: f64| [a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t];
        let len = (b[0] - a[0]).hypot(b[1] - a[1]);
        let start = match on.first() {
            Some(&(t, y)) if t * len < 0.03 => y,
            _ => index.near(a)?,
        };
        out.push([a[0], start, a[1]]);
        for &(t, y) in &on {
            if t * len >= 0.03 && (1.0 - t) * len >= 0.03 {
                let p = at(t);
                out.push([p[0], y, p[1]]);
            }
        }
    }
    // Points almost on top of one another would make faces with no width.
    out.dedup_by(|a, b| (a[0] - b[0]).hypot(a[2] - b[2]) < 0.05);
    if let (Some(first), Some(last)) = (out.first().copied(), out.last().copied()) {
        if out.len() > 1 && (first[0] - last[0]).hypot(first[2] - last[2]) < 0.05 {
            out.pop();
        }
    }
    (out.len() >= 3).then_some(out)
}

fn vertex(p: [f64; 3], normal: [f32; 3], uv_m: f64) -> Vertex {
    let pos = [p[0] as f32, p[1] as f32, p[2] as f32];
    Vertex {
        pos,
        normal,
        uv: [(p[0] / uv_m) as f32, (p[2] / uv_m) as f32],
    }
}

/// Triangulates the inside of `outline` (heights at its points), pushing into `mesh`.
pub(super) fn fill(mesh: &mut MeshData, outline: &[[f64; 3]], lift: f64, uv_m: f64) {
    let mut cdt = ConstrainedDelaunayTriangulation::<SpadePoint<f64>>::new();
    let mut handles = Vec::with_capacity(outline.len());
    let mut heights: Vec<f64> = Vec::new();
    for p in outline {
        let Ok(h) = cdt.insert(SpadePoint::new(p[0], p[2])) else {
            return;
        };
        if h.index() == heights.len() {
            heights.push(p[1]);
        }
        handles.push(h);
    }
    for i in 0..handles.len() {
        let (a, b) = (handles[i], handles[(i + 1) % handles.len()]);
        if a != b && cdt.can_add_constraint(a, b) {
            cdt.add_constraint(a, b);
        }
    }
    let shape: Shape = vec![outline.iter().map(|p| [p[0], p[2]]).collect()];
    for face in cdt.inner_faces() {
        let corners = face.vertices().map(|v| {
            let p = v.position();
            [p.x, heights[v.fix().index()] + lift, p.y]
        });
        let mid = [
            (corners[0][0] + corners[1][0] + corners[2][0]) / 3.0,
            (corners[0][2] + corners[1][2] + corners[2][2]) / 3.0,
        ];
        let thin = (corners[1][0] - corners[0][0]) * (corners[2][2] - corners[0][2])
            - (corners[1][2] - corners[0][2]) * (corners[2][0] - corners[0][0]);
        if thin.abs() < 2e-3 || !shape_contains(&shape, mid) {
            continue;
        }
        let v = corners.map(|p| vertex(p, [0.0, 1.0, 0.0], uv_m));
        mesh.push_tri(v[0], v[1], v[2]);
    }
}

/// The asphalt laid under the rounded ends of an island, a little lower than the carriageway: they
/// are paved by the core, and where it drops a crumb of them the car would see through the road.
/// Only there: across a large island, whose ground is not a plane, it would come out through the top.
fn bed(island: &Island, index: &RimIndex, mean: f64, i: usize) -> Option<MeshData> {
    let mut bed = MeshData::new(
        format!("1ROAD_island_bed_{i}"),
        "island",
        SurfaceKind::Road,
        MeshMaterial::Asphalt,
        true,
    );
    for piece in &island.bed {
        let Some(outer) = piece.first() else {
            continue;
        };
        let n = outer.len();
        let outline: Vec<[f64; 3]> = (0..n)
            .flat_map(|k| {
                let (a, b) = (outer[k], outer[(k + 1) % n]);
                let len = (b[0] - a[0]).hypot(b[1] - a[1]);
                let pieces = (len / BED_STEP_M).ceil().max(1.0) as usize;
                (0..pieces).map(move |s| {
                    let t = s as f64 / pieces as f64;
                    [a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t]
                })
            })
            .map(|p| [p[0], index.near(p).unwrap_or(mean), p[1]])
            .collect();
        fill(&mut bed, &outline, -BED_DEPTH_M, 4.0);
    }
    (!bed.indices.is_empty()).then_some(bed)
}

/// The meshes of the islands: the kerb (its face and its stone) and the top. `meshes` are the ones
/// the core made, whose heights the islands take.
pub fn island_meshes<'a>(
    islands: &[Island],
    meshes: impl Iterator<Item = &'a MeshData>,
) -> Vec<(PlanPoint, Vec<MeshData>)> {
    let index = RimIndex::new(islands, meshes);
    let mut out = Vec::new();
    for (i, island) in islands.iter().enumerate() {
        let Some(edge) = rim(&island.ring, &index) else {
            continue;
        };
        let new = |name: &str, material: MeshMaterial| {
            MeshData::new(
                format!("1PAVEMENT_island_{name}_{i}"),
                "island",
                SurfaceKind::Pavement,
                material,
                true,
            )
        };
        let mut kerb = new("kerb", MeshMaterial::Concrete);
        let mut top = new("top", MeshMaterial::Concrete);
        let n = edge.len();
        // Inward bisector at every point, for the stone of the kerb.
        let dir = |a: [f64; 3], b: [f64; 3]| {
            let (dx, dz) = (b[0] - a[0], b[2] - a[2]);
            let l = dx.hypot(dz).max(1e-9);
            [dx / l, dz / l]
        };
        let inner: Vec<[f64; 3]> = (0..n)
            .map(|k| {
                let p = edge[k];
                let a = dir(edge[(k + n - 1) % n], p);
                let b = dir(p, edge[(k + 1) % n]);
                // Left of the walk is inside a counter-clockwise ring.
                let na = [-a[1], a[0]];
                let nb = [-b[1], b[0]];
                let m = [na[0] + nb[0], na[1] + nb[1]];
                let k2 = (1.0 + na[0] * nb[0] + na[1] * nb[1]).max(0.5);
                [
                    p[0] + m[0] / k2 * KERB_TOP_M,
                    p[1],
                    p[2] + m[1] / k2 * KERB_TOP_M,
                ]
            })
            .collect();
        let lift = |p: [f64; 3], by: f64| [p[0], p[1] + by, p[2]];
        let kerbs: Vec<f64> = edge.iter().map(|p| island.kerb_at([p[0], p[2]])).collect();
        let mut along = 0.0;
        for k in 0..n {
            let j = (k + 1) % n;
            let (a, b) = (edge[k], edge[j]);
            let d = dir(a, b);
            let len = (b[0] - a[0]).hypot(b[2] - a[2]);
            let out_n = [d[1] as f32, 0.0, -d[0] as f32];
            let (u0, u1) = ((along / 2.0) as f32, ((along + len) / 2.0) as f32);
            along += len;
            let face = |p: [f64; 3], u: f32, v: f32| Vertex {
                pos: [p[0] as f32, p[1] as f32, p[2] as f32],
                normal: out_n,
                uv: [u, v],
            };
            // The face, seen from the road.
            kerb.push_quad(
                face(lift(a, -0.02), u0, 0.15),
                face(lift(a, kerbs[k]), u0, 0.0),
                face(lift(b, kerbs[j]), u1, 0.0),
                face(lift(b, -0.02), u1, 0.15),
            );
            let stone = [
                lift(a, kerbs[k]),
                lift(b, kerbs[j]),
                lift(inner[j], kerbs[j]),
                lift(inner[k], kerbs[k]),
            ]
            .map(|p| vertex(p, [0.0, 1.0, 0.0], 1.0));
            for t in [[0, 1, 2], [0, 2, 3]] {
                let v = t.map(|c| stone[c]);
                let side = |k: usize, axis: usize| v[k].pos[axis] - v[0].pos[axis];
                if (side(1, 0) * side(2, 2) - side(1, 2) * side(2, 0)).abs() < 2e-3 {
                    continue;
                }
                kerb.push_tri(v[0], v[1], v[2]);
            }
        }
        // The top starts where the stone ends; where the stones of a narrow end cross each other
        // the outline is used instead.
        let inner_ring: Ring = inner.iter().map(|p| [p[0], p[2]]).collect();
        let simple = ring_area(&inner_ring) > 0.0
            && offset(&[vec![island.ring.clone()]], -KERB_TOP_M * 1.5).len() == 1;
        let base = if simple { &inner } else { &edge };
        let area = ring_area(&island.ring);
        if area > GREEN_AREA_M2 {
            let mut green = new("green", MeshMaterial::Grass);
            let middle = offset(&[vec![island.ring.clone()]], -GREEN_RIM_M);
            if let Some(ring) = middle.first().and_then(|s| s.first()) {
                let mean = edge.iter().map(|p| p[1]).sum::<f64>() / n as f64;
                let points: Vec<[f64; 3]> = ccw(ring)
                    .iter()
                    .map(|p| [p[0], index.near(*p).unwrap_or(mean), p[1]])
                    .collect();
                fill(&mut green, &points, KERB_HEIGHT_M + 0.02, 6.0);
            }
            if !green.indices.is_empty() {
                out.push((island.ring[0], vec![green]));
            }
        }
        let raised: Vec<[f64; 3]> = base
            .iter()
            .zip(&kerbs)
            .map(|(&p, &h)| lift(p, h))
            .collect();
        fill(&mut top, &raised, 0.0, 4.0);
        out.push((island.ring[0], vec![kerb, top]));
        if !island.bed.is_empty() {
            let mean = edge.iter().map(|p| p[1]).sum::<f64>() / n as f64;
            if let Some(bed) = bed(island, &index, mean, i) {
                out.push((island.ring[0], vec![bed]));
            }
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::super::plan::{build_plan, PlanConfig, SurfaceClass};
    use super::*;

    fn street(points: &[PlanPoint]) -> PlanWay {
        PlanWay {
            points: points.to_vec(),
            heights: vec![10.0; points.len()],
            footpath: false,
            kind: crate::types::HighwayKind::Residential,
            oneway: false,
            bridge: false,
            material: MeshMaterial::Asphalt,
            on_route: false,
            carriageway_m: 6.0,
            shoulder_m: 0.0,
            verge_m: 3.0,
            verge_widths: Vec::new(),
            sidewalk_m: [0.0; 2],
            parking_m: [0.0; 2],
            trim_m: Vec::new(),
        }
    }

    fn triangle() -> Vec<PlanWay> {
        vec![
            street(&[[-40.0, 0.0], [0.0, 0.0], [50.0, 0.0], [90.0, 0.0]]),
            street(&[[0.0, 0.0], [25.0, 22.0], [50.0, 0.0]]),
        ]
    }

    #[test]
    fn the_triangle_of_a_fork_is_an_island_with_rounded_ends() {
        let ways = triangle();
        let mut plan = build_plan(&ways, &PlanConfig::default());
        let islands = cut_traffic_islands(&mut plan, &ways, &[]);
        assert_eq!(islands.len(), 1);
        let island = &islands[0];
        assert!(ring_area(&island.ring) < ring_area(&island.hole) - 1.0);
        assert_eq!(plan.class_at([25.0, 9.0]), Some(SurfaceClass::Paving));
        // The end the rounding took off is asphalt.
        let tip = island
            .hole
            .iter()
            .copied()
            .min_by(|a, b| a[0].total_cmp(&b[0]))
            .unwrap();
        let just_in = [tip[0] + 0.6, tip[1] + 0.25];
        assert_eq!(plan.class_at(just_in), Some(SurfaceClass::Carriageway));
    }

    #[test]
    fn a_small_gap_is_asphalt_unless_one_way_roads_split_round_it() {
        // A fork whose two branches meet the through road again after a few metres.
        let mut ways = vec![
            street(&[[-40.0, 0.0], [0.0, 0.0], [30.0, 0.0], [70.0, 0.0]]),
            street(&[[0.0, 0.0], [15.0, 14.0], [30.0, 0.0]]),
        ];
        let mut plan = build_plan(&ways, &PlanConfig::default());
        let hole = [15.0, 5.5];
        assert_ne!(plan.class_at(hole), Some(SurfaceClass::Carriageway));
        assert!(cut_traffic_islands(&mut plan, &ways, &[]).is_empty());
        assert_eq!(plan.class_at(hole), Some(SurfaceClass::Carriageway));

        for way in &mut ways {
            way.oneway = true;
        }
        let mut plan = build_plan(&ways, &PlanConfig::default());
        assert_eq!(cut_traffic_islands(&mut plan, &ways, &[]).len(), 1);
    }

    #[test]
    fn the_kerb_beside_the_stage_is_flush() {
        let mut ways = triangle();
        ways[0].on_route = true;
        let mut plan = build_plan(&ways, &PlanConfig::default());
        let island = cut_traffic_islands(&mut plan, &ways, &[]).remove(0);
        // The side along the stage, three metres from its centreline, and the far point.
        assert_eq!(island.kerb_at([25.0, 2.9]), FLUSH_M);
        assert_eq!(island.kerb_at([25.0, 15.0]), KERB_HEIGHT_M);
    }

    #[test]
    fn a_block_with_a_house_is_not_an_island() {
        let ways = triangle();
        let mut plan = build_plan(&ways, &PlanConfig::default());
        let house = vec![[20.0, 6.0], [30.0, 6.0], [30.0, 10.0]];
        assert!(cut_traffic_islands(&mut plan, &ways, &[house]).is_empty());
    }

    #[test]
    fn a_long_median_follows_the_road_between_its_corners() {
        let ring: Ring = vec![[0.0, 0.0], [120.0, 0.0], [120.0, 6.0], [0.0, 6.0]];
        let island = Island {
            hole: ring.clone(),
            ring,
            noses: Vec::new(),
            bed: Vec::new(),
            stage: Vec::new(),
        };
        // The road dips a metre half way.
        let road_at = |x: f64| 10.0 - (x * std::f64::consts::PI / 120.0).sin();
        let mut road = MeshData::new(
            "1ROAD_core_0_0",
            "road",
            SurfaceKind::Road,
            MeshMaterial::Asphalt,
            true,
        );
        road.vertices = (0..=40)
            .map(|i| f64::from(i) * 3.0)
            .flat_map(|x| [[x, road_at(x), 0.0], [x, road_at(x), 6.0]])
            .map(|p| vertex(p, [0.0, 1.0, 0.0], 1.0))
            .collect();
        let made = island_meshes(&[island], std::iter::once(&road));
        let kerb = &made[0].1[0];
        assert!(kerb.vertices.iter().any(|v| (v.pos[0] - 60.0).abs() < 2.0), "none half way");
        for v in &kerb.vertices {
            let over = f64::from(v.pos[1]) - road_at(f64::from(v.pos[0]));
            assert!((-0.05..KERB_HEIGHT_M + 0.05).contains(&over), "{over} at {:?}", v.pos);
        }
    }

    #[test]
    fn the_island_stands_a_kerb_over_the_asphalt_with_its_faces_outwards() {
        let ways = triangle();
        let mut plan = build_plan(&ways, &PlanConfig::default());
        let islands = cut_traffic_islands(&mut plan, &ways, &[]);
        let mut road = MeshData::new(
            "1ROAD_core_0_0",
            "road",
            SurfaceKind::Road,
            MeshMaterial::Asphalt,
            true,
        );
        road.vertices = islands[0]
            .ring
            .iter()
            .map(|p| vertex([p[0], 10.0, p[1]], [0.0, 1.0, 0.0], 1.0))
            .collect();
        let made = island_meshes(&islands, std::iter::once(&road));
        let meshes = &made[0].1;
        let (kerb, top) = (&meshes[0], &meshes[1]);
        assert!(!top.indices.is_empty());
        for v in &top.vertices {
            assert!((f64::from(v.pos[1]) - 10.0 - KERB_HEIGHT_M).abs() < 1e-3);
        }
        // The bed closes the rounded ends, just under the asphalt, and stays out of the middle.
        assert_eq!(made.len(), 2);
        let bed = &made[1].1[0];
        let covers = |p: PlanPoint| {
            bed.indices.chunks(3).any(|tri| {
                let q = [0, 1, 2].map(|k| bed.vertices[tri[k] as usize].pos.map(f64::from));
                let side = |a: usize, b: usize| {
                    (q[b][0] - q[a][0]) * (p[1] - q[a][2]) - (q[b][2] - q[a][2]) * (p[0] - q[a][0])
                };
                let s = [side(0, 1), side(1, 2), side(2, 0)];
                s.iter().all(|v| *v >= -1e-6) || s.iter().all(|v| *v <= 1e-6)
            })
        };
        for nose in &islands[0].noses {
            // Its sharp point: the far one from the middle of the island.
            let tip = nose[0]
                .iter()
                .copied()
                .max_by(|a, b| {
                    let d = |p: &PlanPoint| (p[0] - 25.0).hypot(p[1] - 8.0);
                    d(a).total_cmp(&d(b))
                })
                .unwrap();
            assert!(covers(tip), "an end of the island has no bed");
        }
        assert!(!islands[0].noses.is_empty() && !covers([25.0, 8.0]));
        assert!(bed.vertices.iter().all(|v| (f64::from(v.pos[1]) - 10.0 + BED_DEPTH_M).abs() < 1e-3));
        let centre = [25.0_f32, 8.0];
        for tri in kerb.indices.chunks(3) {
            let v = [0, 1, 2].map(|k| kerb.vertices[tri[k] as usize]);
            if v[0].normal[1] < 0.5 {
                let out = (v[0].pos[0] - centre[0]) * v[0].normal[0]
                    + (v[0].pos[2] - centre[1]) * v[0].normal[2];
                assert!(out > 0.0, "kerb face turned inwards");
                let a = v[0].pos;
                let e1 = [0, 1, 2].map(|k| v[1].pos[k] - a[k]);
                let e2 = [0, 1, 2].map(|k| v[2].pos[k] - a[k]);
                let geo = [
                    e1[1] * e2[2] - e1[2] * e2[1],
                    e1[2] * e2[0] - e1[0] * e2[2],
                    e1[0] * e2[1] - e1[1] * e2[0],
                ];
                let dot: f32 = (0..3).map(|k| geo[k] * v[0].normal[k]).sum();
                assert!(dot > 0.0, "kerb face wound the wrong way");
            }
        }
    }
}
