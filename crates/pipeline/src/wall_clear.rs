// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 TerraCorsa Contributors

//! No collision wall across a carriageway.
//!
//! Walls are laid from the profile of their own road, before the surface that is finally driven is
//! known. Once it is, three rules are applied to the finished meshes:
//!
//! - the faces under a bridge (end of the slab, abutment) end below the asphalt wherever a
//!   carriageway crosses them; what reached the road is left as visual only;
//! - parapets, railings and retaining walls are cut, with a vertical end, where another
//!   carriageway passes at their level;
//! - a guard rail is also cut before a building, its new ends go down to the ground, and a piece
//!   too short to be a barrier is dropped.

use std::collections::BTreeMap;

use terracorsa_road_solver::{GeneratedScene, MeshData, Vertex};

/// A wall that reaches this close under the asphalt is in the way of the car (m).
const UNDER_M: f64 = 0.05;
/// Height over a carriageway up to which a wall belongs to its level (m).
const LEVEL_M: f64 = 2.5;
/// Road this far around a point, at the same height, makes it a point inside the carriageway (m).
const INSIDE_M: f64 = 0.25;
/// How far below the asphalt the faces under a bridge end (m).
const BELOW_M: f64 = 0.10;
/// Higher than this over the road, a face under a bridge is not this road's to lower (m).
const BRIDGE_REACH_M: f64 = 0.6;
/// The visual lip left where a face was lowered stays this far under the asphalt (m).
const LIP_UNDER_M: f64 = 0.01;
/// Room between a guard rail and a building (m).
const HOUSE_ROOM_M: f64 = 0.3;
/// Length over which a cut end of a guard rail goes down, and how far (m).
const RAIL_RAMP_M: f64 = 4.0;
const RAIL_SINK_M: f64 = 0.92;
/// Spacing of the samples taken on a triangle (m).
const SAMPLE_M: f64 = 0.2;
const CELL_M: f64 = 2.0;

const ROADS: [&str; 5] =
    ["1ROAD", "1GRAVEL_core_gravel_", "1GRAVEL_road_", "1GRAVEL_branch", "1GRAVEL_main"];
const NOT_CARRIAGEWAY: &str = "shoulder";
const UNDER_BRIDGE: [&str; 3] =
    ["1WALL_bridge_deck_", "1WALL_core_abutment_", "1WALL_bridge_abutment_"];
const CUT: [&str; 8] = [
    "1WALL_bridge_parapet_",
    "1WALL_bridge_stone_",
    "bridge_railing_",
    "1WALL_parapet_",
    "parapet_l_",
    "parapet_r_",
    "1WALL_retaining_",
    "1WALL_core_levels_",
];
const RAILS: [&str; 5] = [
    "guardrail_posts_",
    "guardrail_l_",
    "guardrail_r_",
    "1WALL_guardrail_l_",
    "1WALL_guardrail_r_",
];

type P3 = [f64; 3];

pub(crate) fn point(v: &Vertex) -> P3 {
    [f64::from(v.pos[0]), f64::from(v.pos[1]), f64::from(v.pos[2])]
}

pub(crate) fn cell(v: f64, size: f64) -> i64 {
    (v / size).floor() as i64
}

/// The triangles of the carriageways, by plan cell.
#[derive(Default)]
pub(crate) struct Roads {
    triangles: Vec<[P3; 3]>,
    cells: BTreeMap<(i64, i64), Vec<usize>>,
}

impl Roads {
    pub(crate) fn add(&mut self, mesh: &MeshData) {
        for tri in mesh.indices.chunks_exact(3) {
            self.add_triangle([0, 1, 2].map(|k| point(&mesh.vertices[tri[k] as usize])));
        }
    }

    pub(crate) fn add_triangle(&mut self, p: [P3; 3]) {
        let id = self.triangles.len();
        let span = |axis: usize| {
            let low = p[0][axis].min(p[1][axis]).min(p[2][axis]);
            let high = p[0][axis].max(p[1][axis]).max(p[2][axis]);
            cell(low, CELL_M)..=cell(high, CELL_M)
        };
        for x in span(0) {
            for z in span(2) {
                self.cells.entry((x, z)).or_default().push(id);
            }
        }
        self.triangles.push(p);
    }

    /// Heights of every carriageway over or under a plan point.
    pub(crate) fn heights(&self, x: f64, z: f64) -> impl Iterator<Item = f64> + '_ {
        let here = self.cells.get(&(cell(x, CELL_M), cell(z, CELL_M)));
        here.into_iter().flatten().filter_map(move |&i| {
            let [a, b, c] = self.triangles[i];
            let d = (b[0] - a[0]) * (c[2] - a[2]) - (b[2] - a[2]) * (c[0] - a[0]);
            if d.abs() < 1e-9 {
                return None;
            }
            let u = ((x - a[0]) * (c[2] - a[2]) - (z - a[2]) * (c[0] - a[0])) / d;
            let v = ((b[0] - a[0]) * (z - a[2]) - (b[2] - a[2]) * (x - a[0])) / d;
            (u >= -1e-6 && v >= -1e-6 && u + v <= 1.0 + 1e-6)
                .then(|| a[1] + u * (b[1] - a[1]) + v * (c[1] - a[1]))
        })
    }

    fn around(p: P3) -> [[f64; 2]; 4] {
        let [x, _, z] = p;
        [[x + INSIDE_M, z], [x - INSIDE_M, z], [x, z + INSIDE_M], [x, z - INSIDE_M]]
    }

    /// Whether `p` stands inside a carriageway, at its level and not safely under it.
    fn blocks(&self, p: P3) -> bool {
        self.heights(p[0], p[2]).any(|h| {
            p[1] - h > -UNDER_M
                && p[1] - h < LEVEL_M
                && Self::around(p)
                    .iter()
                    .all(|q| self.heights(q[0], q[1]).any(|other| (other - h).abs() < 0.3))
        })
    }

    /// The height of the carriageway at or beside `p` that a face under a bridge reaches.
    fn reached_by(&self, p: P3) -> Option<f64> {
        std::iter::once([p[0], p[2]])
            .chain(Self::around(p))
            .flat_map(|q| self.heights(q[0], q[1]))
            .filter(|h| p[1] - h > -BELOW_M && p[1] - h < BRIDGE_REACH_M)
            .min_by(f64::total_cmp)
    }
}

pub(crate) fn lerp(a: &Vertex, b: &Vertex, t: f64) -> Vertex {
    let t = t as f32;
    let mix = |a: f32, b: f32| a + (b - a) * t;
    Vertex {
        pos: std::array::from_fn(|k| mix(a.pos[k], b.pos[k])),
        normal: std::array::from_fn(|k| mix(a.normal[k], b.normal[k])),
        uv: std::array::from_fn(|k| mix(a.uv[k], b.uv[k])),
    }
}

/// The points of a triangle, [`SAMPLE_M`] apart or less.
fn samples(tri: &[Vertex; 3]) -> impl Iterator<Item = P3> {
    let p = [point(&tri[0]), point(&tri[1]), point(&tri[2])];
    let edge = |a: usize, b: usize| {
        (0..3).map(|k| (p[a][k] - p[b][k]) * (p[a][k] - p[b][k])).sum::<f64>().sqrt()
    };
    let n = (edge(0, 1).max(edge(1, 2)).max(edge(2, 0)) / SAMPLE_M).ceil().clamp(1.0, 60.0) as usize;
    (0..=n).flat_map(move |i| {
        (0..=n - i).map(move |j| {
            let (u, v) = (i as f64 / n as f64, j as f64 / n as f64);
            std::array::from_fn(|k| p[0][k] + (p[1][k] - p[0][k]) * u + (p[2][k] - p[0][k]) * v)
        })
    })
}

pub(crate) fn triangles(mesh: &MeshData) -> impl Iterator<Item = [Vertex; 3]> + '_ {
    mesh.indices
        .chunks_exact(3)
        .map(|t| [0, 1, 2].map(|k| mesh.vertices[t[k] as usize]))
}

/// Replaces the triangles of a mesh, keeping only the vertices they use.
pub(crate) fn set_triangles(mesh: &mut MeshData, list: &[[Vertex; 3]]) {
    mesh.vertices.clear();
    mesh.indices.clear();
    let mut seen: BTreeMap<[u32; 8], u32> = BTreeMap::new();
    for tri in list {
        for v in tri {
            let key = [
                v.pos[0], v.pos[1], v.pos[2], v.normal[0], v.normal[1], v.normal[2], v.uv[0],
                v.uv[1],
            ]
            .map(f32::to_bits);
            let index = *seen.entry(key).or_insert_with(|| {
                mesh.vertices.push(*v);
                (mesh.vertices.len() - 1) as u32
            });
            mesh.indices.push(index);
        }
    }
}

/// The part of a polygon where `side(point)` is not negative.
fn clip(polygon: &[Vertex], side: impl Fn(P3) -> f64) -> Vec<Vertex> {
    let mut out = Vec::new();
    for (i, a) in polygon.iter().enumerate() {
        let b = &polygon[(i + 1) % polygon.len()];
        let (sa, sb) = (side(point(a)), side(point(b)));
        if sa >= 0.0 {
            out.push(*a);
        }
        if (sa >= 0.0) != (sb >= 0.0) {
            out.push(lerp(a, b, sa / (sa - sb)));
        }
    }
    out
}

/// What is left of a triangle of a wall once the parts inside a carriageway are cut away by
/// vertical planes across the run of the wall. `None` when the triangle is clear.
fn cut_triangle(tri: &[Vertex; 3], roads: &Roads) -> Option<Vec<[Vertex; 3]>> {
    if !samples(tri).any(|p| roads.blocks(p)) {
        return None;
    }
    let p = [point(&tri[0]), point(&tri[1]), point(&tri[2])];
    let (mut run, mut longest) = ([1.0, 0.0], 0.0);
    for (a, b) in [(0, 1), (1, 2), (2, 0)] {
        let d = [p[b][0] - p[a][0], p[b][2] - p[a][2]];
        let len = d[0].hypot(d[1]);
        if len > longest {
            (run, longest) = ([d[0] / len, d[1] / len], len);
        }
    }
    let along = move |q: P3| q[0] * run[0] + q[2] * run[1];
    let t = [along(p[0]), along(p[1]), along(p[2])];
    let low = t[0].min(t[1]).min(t[2]);
    let span = t[0].max(t[1]).max(t[2]) - low;
    if span < 0.02 {
        return Some(Vec::new());
    }
    let n = (span / (SAMPLE_M * 0.5)).ceil() as usize;
    let width = span / n as f64;
    let free: Vec<bool> = (0..n)
        .map(|i| {
            // The section of the triangle half way along this slice, and both of its sides.
            [0.02, 0.5, 0.98].iter().all(|f| {
                let at = low + (i as f64 + f) * width;
                // A slab and not a plane: rounding can leave a plane without a single point, and an
                // empty section would pass for a clear one.
                let section = clip(tri, |q| along(q) - at + 1e-3);
                let section = clip(&section, |q| at + 1e-3 - along(q));
                section.iter().enumerate().all(|(k, a)| {
                    let b = &section[(k + 1) % section.len()];
                    let (a3, b3) = (point(a), point(b));
                    let len = (0..3).map(|j| (b3[j] - a3[j]) * (b3[j] - a3[j])).sum::<f64>().sqrt();
                    let m = (len / SAMPLE_M).ceil().max(1.0) as usize;
                    (0..=m).all(|s| !roads.blocks(point(&lerp(a, b, s as f64 / m as f64))))
                })
            })
        })
        .collect();
    let mut kept = Vec::new();
    let mut i = 0;
    while i < n {
        if !free[i] {
            i += 1;
            continue;
        }
        let start = i;
        while i < n && free[i] {
            i += 1;
        }
        let (from, to) = (low + start as f64 * width, low + i as f64 * width);
        let piece = clip(tri, |q| along(q) - from);
        let piece = clip(&piece, |q| to - along(q));
        for k in 1..piece.len().saturating_sub(1) {
            kept.push([piece[0], piece[k], piece[k + 1]]);
        }
    }
    Some(kept)
}

fn cut_mesh(mesh: &mut MeshData, roads: &Roads) -> usize {
    let mut list = Vec::new();
    let mut cut = 0;
    for tri in triangles(mesh) {
        match cut_triangle(&tri, roads) {
            Some(kept) => {
                cut += 1;
                list.extend(kept);
            }
            None => list.push(tri),
        }
    }
    if cut > 0 {
        set_triangles(mesh, &list);
    }
    cut
}

/// Splits a triangle until no edge is longer in plan than `max`.
fn split(tri: [Vertex; 3], max: f64, out: &mut Vec<[Vertex; 3]>) {
    let len = |a: usize, b: usize| {
        let (p, q) = (point(&tri[a]), point(&tri[b]));
        (p[0] - q[0]).hypot(p[2] - q[2])
    };
    let (mut edge, mut longest) = (0, len(0, 1));
    for k in 1..3 {
        let l = len(k, (k + 1) % 3);
        if l > longest {
            (edge, longest) = (k, l);
        }
    }
    if longest <= max {
        out.push(tri);
        return;
    }
    let (a, b, c) = (tri[edge], tri[(edge + 1) % 3], tri[(edge + 2) % 3]);
    let mid = lerp(&a, &b, 0.5);
    split([a, mid, c], max, out);
    split([mid, b, c], max, out);
}

/// Lowers a face under a bridge below every carriageway it reaches. Returns the visual lip that
/// keeps what was drawn up to the asphalt, when there was something to lower.
fn lower_mesh(mesh: &mut MeshData, roads: &Roads) -> Option<MeshData> {
    let mut list = Vec::new();
    let mut lip = Vec::new();
    for tri in triangles(mesh) {
        if !samples(&tri).any(|p| roads.reached_by(p).is_some()) {
            list.push(tri);
            continue;
        }
        let mut parts = Vec::new();
        split(tri, 0.5, &mut parts);
        for part in parts {
            let reached = part.map(|v| roads.reached_by(point(&v)));
            let at = |under: f64| {
                let mut moved = part;
                for (v, h) in moved.iter_mut().zip(reached) {
                    if let Some(h) = h {
                        v.pos[1] = v.pos[1].min((h - under) as f32);
                    }
                }
                moved
            };
            list.extend(facing(at(BELOW_M)));
            // The lip is what stood between the two heights.
            if reached.iter().any(Option::is_some) && mesh.name.starts_with("1WALL_core_abutment_") {
                let (top, bottom) = (at(LIP_UNDER_M), at(BELOW_M));
                for (a, b) in [(0, 1), (1, 2), (2, 0)] {
                    if top[a].pos[1] > bottom[a].pos[1] && top[b].pos[1] > bottom[b].pos[1] {
                        lip.extend(facing([top[a], top[b], bottom[b]]));
                        lip.extend(facing([top[a], bottom[b], bottom[a]]));
                    }
                }
            }
        }
    }
    set_triangles(mesh, &list);
    (!lip.is_empty()).then(|| {
        let mut visual = mesh.clone();
        visual.name = mesh.name.replacen("1WALL_core_abutment_", "abutment_lip_", 1);
        visual.is_physics = false;
        set_triangles(&mut visual, &lip);
        visual
    })
}

/// A moved triangle wound towards its normals, as every face of the scene is; `None` when moving
/// its corners left it without a surface.
fn facing(tri: [Vertex; 3]) -> Option<[Vertex; 3]> {
    let [a, b, c] = tri.each_ref().map(point);
    let (u, v) = ([b[0] - a[0], b[1] - a[1], b[2] - a[2]], [c[0] - a[0], c[1] - a[1], c[2] - a[2]]);
    let n = [u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2], u[0] * v[1] - u[1] * v[0]];
    if n.iter().map(|k| k * k).sum::<f64>() < 1e-12 {
        return None;
    }
    let along: f64 = (0..3)
        .map(|k| n[k] * tri.iter().map(|w| f64::from(w.normal[k])).sum::<f64>())
        .sum();
    Some(if along >= 0.0 { tri } else { [tri[0], tri[2], tri[1]] })
}

/// Plan rings of the buildings, by cell.
struct Houses<'a> {
    rings: &'a [Vec<[f64; 2]>],
    cells: BTreeMap<(i64, i64), Vec<usize>>,
}

impl<'a> Houses<'a> {
    const CELL: f64 = 16.0;

    fn new(rings: &'a [Vec<[f64; 2]>]) -> Self {
        let mut cells: BTreeMap<(i64, i64), Vec<usize>> = BTreeMap::new();
        for (i, ring) in rings.iter().enumerate() {
            let fold = |axis: usize, start: f64, pick: fn(f64, f64) -> f64| {
                ring.iter().fold(start, |m, p| pick(m, p[axis]))
            };
            let span = |axis| {
                cell(fold(axis, f64::MAX, f64::min) - HOUSE_ROOM_M, Self::CELL)
                    ..=cell(fold(axis, f64::MIN, f64::max) + HOUSE_ROOM_M, Self::CELL)
            };
            if ring.len() < 3 {
                continue;
            }
            for x in span(0) {
                for z in span(1) {
                    cells.entry((x, z)).or_default().push(i);
                }
            }
        }
        Self { rings, cells }
    }

    /// Whether `p` is inside a building or closer than [`HOUSE_ROOM_M`] to its wall.
    fn near(&self, p: [f64; 2]) -> bool {
        let here = self.cells.get(&(cell(p[0], Self::CELL), cell(p[1], Self::CELL)));
        here.into_iter().flatten().any(|&i| {
            let ring = &self.rings[i];
            let mut inside = false;
            for k in 0..ring.len() {
                let (a, b) = (ring[k], ring[(k + 1) % ring.len()]);
                let (dx, dz) = (b[0] - a[0], b[1] - a[1]);
                let len2 = dx * dx + dz * dz;
                let t = if len2 > 0.0 {
                    (((p[0] - a[0]) * dx + (p[1] - a[1]) * dz) / len2).clamp(0.0, 1.0)
                } else {
                    0.0
                };
                if (p[0] - a[0] - dx * t).hypot(p[1] - a[1] - dz * t) < HOUSE_ROOM_M {
                    return true;
                }
                if (a[1] > p[1]) != (b[1] > p[1]) && p[0] < a[0] + dx * (p[1] - a[1]) / dz {
                    inside = !inside;
                }
            }
            inside
        })
    }
}

/// Plan points by cell, to ask how far the nearest one is.
#[derive(Default)]
struct Points(BTreeMap<(i64, i64), Vec<[f64; 2]>>);

impl Points {
    fn add(&mut self, p: [f64; 2]) {
        let list = self.0.entry((cell(p[0], RAIL_RAMP_M), cell(p[1], RAIL_RAMP_M))).or_default();
        if !list.iter().any(|q| (q[0] - p[0]).hypot(q[1] - p[1]) < 0.1) {
            list.push(p);
        }
    }

    /// Distance to the nearest point closer than [`RAIL_RAMP_M`].
    fn distance(&self, p: [f64; 2]) -> Option<f64> {
        let (cx, cz) = (cell(p[0], RAIL_RAMP_M), cell(p[1], RAIL_RAMP_M));
        (-1..=1)
            .flat_map(|i| (-1..=1).map(move |k| (cx + i, cz + k)))
            .filter_map(|key| self.0.get(&key))
            .flatten()
            .map(|q| (q[0] - p[0]).hypot(q[1] - p[1]))
            .filter(|&d| d < RAIL_RAMP_M)
            .min_by(f64::total_cmp)
    }
}

/// Plan points of the connected pieces of the beams that are shorter than a barrier.
fn short_pieces(lists: &[Vec<[Vertex; 3]>]) -> Points {
    let mut ids: BTreeMap<[i64; 3], usize> = BTreeMap::new();
    let mut at: Vec<[f64; 2]> = Vec::new();
    let mut parent: Vec<usize> = Vec::new();
    fn root(parent: &mut [usize], mut i: usize) -> usize {
        while parent[i] != i {
            parent[i] = parent[parent[i]];
            i = parent[i];
        }
        i
    }
    for tri in lists.iter().flatten() {
        let v = tri.map(|v| {
            let p = point(&v);
            *ids.entry(p.map(|c| (c * 100.0).round() as i64)).or_insert_with(|| {
                at.push([p[0], p[2]]);
                parent.push(parent.len());
                parent.len() - 1
            })
        });
        let first = root(&mut parent, v[0]);
        for other in [v[1], v[2]] {
            let r = root(&mut parent, other);
            parent[r] = first;
        }
    }
    let mut pieces: BTreeMap<usize, Vec<[f64; 2]>> = BTreeMap::new();
    for i in 0..at.len() {
        pieces.entry(root(&mut parent, i)).or_default().push(at[i]);
    }
    let mut short = Points::default();
    for piece in pieces.values() {
        let far = |from: [f64; 2]| {
            piece
                .iter()
                .map(|p| ((p[0] - from[0]).hypot(p[1] - from[1]), *p))
                .max_by(|a, b| a.0.total_cmp(&b.0))
                .unwrap_or((0.0, from))
        };
        if far(far(piece[0]).1).0 < terracorsa_road_solver::BIONDA_MIN_RUN_M - 0.5 {
            for p in piece {
                short.add(*p);
            }
        }
    }
    short
}

/// The guard rail of one road: beams, posts and collision blocks, which are cut together.
fn cut_rail(meshes: &mut [&mut MeshData], roads: &Roads, houses: &Houses<'_>) -> usize {
    let blocked = |p: P3| roads.blocks(p) || houses.near([p[0], p[2]]);
    let mut cuts = Points::default();
    let mut any = false;
    let mut lists: Vec<Vec<[Vertex; 3]>> = meshes.iter().map(|m| triangles(m).collect()).collect();
    for tri in lists.iter().flatten() {
        for p in samples(tri).filter(|&p| blocked(p)) {
            cuts.add([p[0], p[2]]);
            any = true;
        }
    }
    if !any {
        return 0;
    }
    // Beam, posts and block of a stretch go together.
    let mut removed = 0;
    let touches = |tri: &[Vertex; 3], points: &Points, reach: f64| {
        samples(tri).any(|p| points.distance([p[0], p[2]]).is_some_and(|d| d < reach))
    };
    // Where the rail is no more: the ramps start from there.
    let mut gone = Points::default();
    let take = |list: &mut Vec<[Vertex; 3]>, points: &Points, reach: f64, gone: &mut Points| {
        let before = list.len();
        list.retain(|tri| {
            let out = touches(tri, points, reach);
            if out {
                samples(tri).for_each(|p| gone.add([p[0], p[2]]));
            }
            !out
        });
        before - list.len()
    };
    for list in &mut lists {
        removed += take(list, &cuts, 0.6, &mut gone);
    }
    let beams: Vec<Vec<[Vertex; 3]>> = meshes
        .iter()
        .zip(&lists)
        .filter(|(m, _)| m.name.starts_with("guardrail_l_") || m.name.starts_with("guardrail_r_"))
        .map(|(_, list)| list.clone())
        .collect();
    let short = short_pieces(&beams);
    for (mesh, list) in meshes.iter_mut().zip(&mut lists) {
        removed += take(list, &short, 0.7, &mut gone);
        set_triangles(mesh, list);
    }
    // Only once everything is out are the new ends known.
    for mesh in meshes.iter_mut() {
        for v in &mut mesh.vertices {
            if let Some(d) = gone.distance([f64::from(v.pos[0]), f64::from(v.pos[2])]) {
                v.pos[1] -= (RAIL_SINK_M * (1.0 - d / RAIL_RAMP_M)) as f32;
            }
        }
    }
    removed
}

/// Applies the three rules to the meshes of a scene. Returns the triangles cut or lowered.
pub fn clear<'a>(
    meshes: impl Iterator<Item = &'a mut MeshData>,
    buildings: &[Vec<[f64; 2]>],
) -> (usize, Vec<MeshData>) {
    let mut roads = Roads::default();
    let mut under = Vec::new();
    let mut walls = Vec::new();
    let mut rails: BTreeMap<String, Vec<&mut MeshData>> = BTreeMap::new();
    for mesh in meshes {
        let name = &mesh.name;
        if ROADS.iter().any(|p| name.starts_with(p))
            && !name.contains(NOT_CARRIAGEWAY)
        {
            roads.add(mesh);
        } else if UNDER_BRIDGE.iter().any(|p| name.starts_with(p)) {
            under.push(mesh);
        } else if CUT.iter().any(|p| name.starts_with(p)) {
            walls.push(mesh);
        } else if let Some(tag) = RAILS.iter().find_map(|p| name.strip_prefix(p)) {
            rails.entry(tag.to_string()).or_default().push(mesh);
        }
    }
    let mut count = 0;
    let mut lips = Vec::new();
    for mesh in under {
        let before = mesh.vertices.len();
        let lip = lower_mesh(mesh, &roads);
        count += usize::from(lip.is_some() || mesh.vertices.len() != before);
        lips.extend(lip);
    }
    for mesh in walls {
        count += cut_mesh(mesh, &roads);
    }
    let houses = Houses::new(buildings);
    for group in rails.values_mut() {
        count += cut_rail(group, &roads, &houses);
    }
    (count, lips)
}

/// [`clear`] over every mesh of a scene; each visual lip joins the chunk of its wall.
pub fn clear_scene(scene: &mut GeneratedScene, buildings: &[Vec<[f64; 2]>]) -> usize {
    let (count, lips) = clear(scene.chunks.iter_mut().flat_map(|c| c.meshes.iter_mut()), buildings);
    for lip in lips {
        let wall = lip.name.replacen("abutment_lip_", "1WALL_core_abutment_", 1);
        if let Some(chunk) =
            scene.chunks.iter_mut().find(|c| c.meshes.iter().any(|m| m.name == wall))
        {
            chunk.meshes.push(lip);
        }
    }
    for chunk in &mut scene.chunks {
        chunk.meshes.retain(|m| !m.indices.is_empty());
    }
    count
}

#[cfg(test)]
mod tests;
