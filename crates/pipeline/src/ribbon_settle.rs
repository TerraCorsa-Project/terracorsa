// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 TerraCorsa Contributors

//! The cheap ribbons beyond the built zone, laid at the exact height of what they join.
//!
//! A ribbon is drawn from the ground and the plan of its road; the carriageway it continues comes
//! out of the surface core with a height, an outline and a cross slope of its own. Whatever the two
//! were planned to do, where they overlap one of them stood over the other and the car met its
//! edge head on. So the finished surfaces have the last word: every point of a ribbon lying on a
//! more important surface goes just under it, and the difference fades out along the ribbon at a
//! slope nobody feels. The built carriageways come first, then the ribbons from the biggest to the
//! smallest, so a lane settles on the road it joins and not the other way round.

use std::cmp::Reverse;
use std::collections::{BinaryHeap, HashMap, HashSet};

use terracorsa_road_solver::{MeshData, SurfaceKind, Vertex};

use crate::wall_clear::{cell, lerp, point, set_triangles, triangles, Roads};

/// Two surfaces farther apart than this are on different levels: a bridge and what it crosses (m).
const SAME_LEVEL_M: f64 = 1.3;
/// How far under the surface it joins a ribbon lies at the edge of that surface (m): less than the
/// wheel feels, enough for the two not to flicker.
const EDGE_SINK_M: f64 = 0.008;
/// A part of a ribbon standing over another part of the same ribbon by more than this (m) is a
/// step of one against the other: the lower part goes under the higher one, as it does under a
/// road, and the difference fades out along the ribbon.
const OWN_OVER_M: f64 = 0.02;
/// The same well inside it, where only the ribbon showing through matters (m).
const DEEP_SINK_M: f64 = 0.05;
/// A point with the surface this far all around is well inside it (m).
const DEEP_M: f64 = 1.2;
/// Longest edge of the triangles of a ribbon where it runs over another surface (m).
const FINE_EDGE_M: f64 = 0.7;
/// Passes of the refinement, each one halving what is still too long: 0.7 m out of 90 m.
const REFINE_PASSES: usize = 16;
/// Extra slope the ribbon may take to give the difference back.
const FADE_GRADE: f64 = 0.04;
const FADE_MIN_M: f64 = 12.0;
const FADE_MAX_M: f64 = 50.0;
/// Passes that even out the correction where two edges ask for different ones.
const SMOOTH_PASSES: usize = 16;
/// What stands beside a ribbon follows it up to this distance (m).
const BESIDE_M: f64 = 6.0;
/// The ground stays this far under a corrected ribbon (m).
const GROUND_UNDER_M: f64 = 0.05;

/// What the pass did.
#[derive(Debug, Default, Clone, Copy, PartialEq)]
pub struct Settled {
    /// Ribbons that ran over another surface.
    pub ribbons: usize,
    /// Largest correction (m).
    pub max_m: f64,
}

/// Whether a car drives on this finished mesh of the built zone.
fn is_carriageway(mesh: &MeshData) -> bool {
    let name = mesh.name.as_str();
    ["1ROAD", "1GRAVEL", "1DIRT"].iter().any(|p| name.starts_with(p))
        && !["_tile", "island_bed", "_edge", "_decor_"].iter().any(|p| name.contains(p))
}

fn is_ribbon(mesh: &MeshData) -> bool {
    mesh.is_physics
        && mesh.name.contains("_decor_")
        && matches!(
            mesh.surface_kind,
            SurfaceKind::Road | SurfaceKind::Gravel | SurfaceKind::Dirt | SurfaceKind::Pavement
        )
}

/// What hangs from a ribbon and moves with it: the bench it sits on and the faces of its edges.
fn is_beside(mesh: &MeshData) -> bool {
    mesh.name.contains("decor_bench") || mesh.name.starts_with("DECOR_road_faces")
}

type Key = [i64; 3];

fn key(v: &Vertex) -> Key {
    point(v).map(|c| (c * 100.0).round() as i64)
}

fn root(parent: &mut [usize], mut i: usize) -> usize {
    while parent[i] != i {
        parent[i] = parent[parent[i]];
        i = parent[i];
    }
    i
}

/// One ribbon: triangles that share points, with the mesh each one belongs to.
struct Ribbon {
    triangles: Vec<(usize, [Vertex; 3])>,
    area: f64,
}

fn plan_area(t: &[Vertex; 3]) -> f64 {
    let [a, b, c] = [point(&t[0]), point(&t[1]), point(&t[2])];
    0.5 * ((b[0] - a[0]) * (c[2] - a[2]) - (b[2] - a[2]) * (c[0] - a[0])).abs()
}

/// The ribbons of the decor, the biggest first.
fn ribbons_of(decor: &[MeshData]) -> Vec<Ribbon> {
    let mut ids: HashMap<Key, usize> = HashMap::new();
    let mut parent: Vec<usize> = Vec::new();
    let mut all: Vec<(usize, [Vertex; 3], usize)> = Vec::new();
    for (index, mesh) in decor.iter().enumerate().filter(|(_, mesh)| is_ribbon(mesh)) {
        for tri in triangles(mesh) {
            let nodes = [0, 1, 2].map(|k| {
                *ids.entry(key(&tri[k])).or_insert_with(|| {
                    parent.push(parent.len());
                    parent.len() - 1
                })
            });
            let first = root(&mut parent, nodes[0]);
            for other in [nodes[1], nodes[2]] {
                let r = root(&mut parent, other);
                parent[r] = first;
            }
            all.push((index, tri, nodes[0]));
        }
    }
    let mut slot: HashMap<usize, usize> = HashMap::new();
    let mut out: Vec<Ribbon> = Vec::new();
    for (index, tri, node) in all {
        let r = root(&mut parent, node);
        let at = *slot.entry(r).or_insert_with(|| {
            out.push(Ribbon { triangles: Vec::new(), area: 0.0 });
            out.len() - 1
        });
        out[at].area += plan_area(&tri);
        out[at].triangles.push((index, tri));
    }
    // A stable sort: ribbons of the same size keep the order of the meshes.
    out.sort_by(|a, b| b.area.total_cmp(&a.area));
    out
}

/// The surface a car on the ribbon at `p` would be on instead, if there is one at its level.
fn surface_over(roads: &Roads, p: [f64; 3]) -> Option<f64> {
    roads
        .heights(p[0], p[2])
        .filter(|h| (h - p[1]).abs() < SAME_LEVEL_M)
        .max_by(f64::total_cmp)
}

/// The triangles of one ribbon in plan cells, to find where the ribbon stands over itself.
///
/// A ribbon is one connected surface, yet two stretches of it can lie one over the other in plan:
/// a fork whose arms leave at a sharp angle and run together, or a bend doubling back over itself.
/// `roads` holds the built carriageways and the bigger ribbons, not the ribbon being laid, so
/// without this the higher stretch hides the lower one and its edge is a step in the road.
#[derive(Default)]
struct Own {
    tris: Vec<[[f64; 3]; 3]>,
    cells: HashMap<(i64, i64), Vec<usize>>,
}

/// Side of a plan cell of [`Own`] (m).
const OWN_CELL_M: f64 = 2.0;

impl Own {
    fn add(&mut self, t: [[f64; 3]; 3]) {
        let id = self.tris.len();
        let span = |k: usize| {
            let lo = t[0][k].min(t[1][k]).min(t[2][k]);
            let hi = t[0][k].max(t[1][k]).max(t[2][k]);
            (cell(lo, OWN_CELL_M), cell(hi, OWN_CELL_M))
        };
        let (xs, zs) = (span(0), span(2));
        for x in xs.0..=xs.1 {
            for z in zs.0..=zs.1 {
                self.cells.entry((x, z)).or_default().push(id);
            }
        }
        self.tris.push(t);
    }

    /// The lowest and the highest height of the ribbon over `(x, z)`, or `None` where it does not
    /// cover the point.
    fn span_at(&self, x: f64, z: f64) -> Option<(f64, f64)> {
        let here = self.cells.get(&(cell(x, OWN_CELL_M), cell(z, OWN_CELL_M)))?;
        let mut span: Option<(f64, f64)> = None;
        for &id in here {
            let [a, b, c] = self.tris[id];
            let det = (b[2] - c[2]) * (a[0] - c[0]) + (c[0] - b[0]) * (a[2] - c[2]);
            if det.abs() < 1e-9 {
                continue;
            }
            let wa = ((b[2] - c[2]) * (x - c[0]) + (c[0] - b[0]) * (z - c[2])) / det;
            let wb = ((c[2] - a[2]) * (x - c[0]) + (a[0] - c[0]) * (z - c[2])) / det;
            let wc = 1.0 - wa - wb;
            if wa < -1e-6 || wb < -1e-6 || wc < -1e-6 {
                continue;
            }
            let y = wa * a[1] + wb * b[1] + wc * c[1];
            span = Some(match span {
                Some((low, high)) => (low.min(y), high.max(y)),
                None => (y, y),
            });
        }
        span
    }

    /// Height of the part of the ribbon standing over `p` at its own level, when that part is
    /// more than [`OWN_OVER_M`] above it and less than [`SAME_LEVEL_M`] (a crossing at another
    /// level is a bridge, not an overlap).
    fn over(&self, p: [f64; 3]) -> Option<f64> {
        let (_, top) = self.span_at(p[0], p[2])?;
        let rise = top - p[1];
        (rise > OWN_OVER_M && rise < SAME_LEVEL_M).then_some(top)
    }

    /// Whether `p` is on the upper part of an overlap: the ribbon is at its top there and another
    /// part of it lies more than [`OWN_OVER_M`] below, on the same level. That upper part stays
    /// where it is.
    fn is_top(&self, p: [f64; 3]) -> bool {
        let Some((low, top)) = self.span_at(p[0], p[2]) else {
            return false;
        };
        (top - p[1]).abs() < 1e-3 && p[1] - low > OWN_OVER_M && p[1] - low < SAME_LEVEL_M
    }

    /// Whether the ribbon covers `(x, z)` at the height `h`.
    fn covers(&self, x: f64, z: f64, h: f64) -> bool {
        self.span_at(x, z)
            .is_some_and(|(low, top)| low - 1e-6 <= h && h <= top + 1e-6)
    }
}

/// The nearest surface at the level of `p` within a step of it, when none is over it.
fn surface_beside(roads: &Roads, p: [f64; 3]) -> Option<f64> {
    [0.35, 0.7].iter().find_map(|&r| {
        let d = r * std::f64::consts::FRAC_1_SQRT_2;
        [[r, 0.0], [d, d], [0.0, r], [-d, d], [-r, 0.0], [-d, -d], [0.0, -r], [d, -d]]
            .iter()
            .filter_map(|[x, z]| surface_over(roads, [p[0] + x, p[1], p[2] + z]))
            .min_by(|a, b| (a - p[1]).abs().total_cmp(&(b - p[1]).abs()))
    })
}

/// Corrected points, to carry what stands beside them.
#[derive(Default)]
struct Moves(HashMap<(i64, i64), Vec<([f64; 3], f64)>>);

impl Moves {
    fn add(&mut self, p: [f64; 3], by: f64) {
        self.0
            .entry((cell(p[0], BESIDE_M), cell(p[2], BESIDE_M)))
            .or_default()
            .push((p, by));
    }

    /// The correction of the nearest point at the level of `p`, and how far it is.
    fn near(&self, p: [f64; 3]) -> Option<(f64, f64)> {
        let (cx, cz) = (cell(p[0], BESIDE_M), cell(p[2], BESIDE_M));
        (-1..=1)
            .flat_map(|i| (-1..=1).map(move |k| (cx + i, cz + k)))
            .filter_map(|at| self.0.get(&at))
            .flatten()
            .filter(|(q, _)| (q[1] - p[1]).abs() < SAME_LEVEL_M)
            .map(|(q, by)| ((q[0] - p[0]).hypot(q[2] - p[2]), *by))
            .filter(|(d, _)| *d < BESIDE_M)
            .min_by(|a, b| a.0.total_cmp(&b.0).then(a.1.total_cmp(&b.1)))
    }
}

/// Order of the search along a ribbon: the nearest point first.
#[derive(PartialEq)]
struct Dist(f64);
impl Eq for Dist {}
impl PartialOrd for Dist {
    fn partial_cmp(&self, other: &Self) -> Option<std::cmp::Ordering> {
        Some(self.cmp(other))
    }
}
impl Ord for Dist {
    fn cmp(&self, other: &Self) -> std::cmp::Ordering {
        self.0.total_cmp(&other.0)
    }
}

/// Refines a ribbon until no edge is `too_long`, without opening a crack: an edge is halved for
/// the two triangles that share it or for neither.
///
/// A triangle with an edge to halve halves its longest one as well (longest-edge bisection), which
/// is what keeps the pieces from thinning out for ever and the refinement finite.
fn refine(
    mut list: Vec<(usize, [Vertex; 3])>,
    too_long: impl Fn(&Vertex, &Vertex) -> bool,
) -> Vec<(usize, [Vertex; 3])> {
    type Edge = (Key, Key);
    let edge = |a: &Vertex, b: &Vertex| -> Edge {
        let (a, b) = (key(a), key(b));
        if a <= b { (a, b) } else { (b, a) }
    };
    let length = |a: &Vertex, b: &Vertex| {
        let (p, q) = (point(a), point(b));
        (p[0] - q[0]).hypot(p[2] - q[2])
    };
    // The longest edge first, the same choice whatever corner the triangle starts at.
    let turned = |t: &[Vertex; 3]| -> [Vertex; 3] {
        let longest = (0..3)
            .max_by(|&i, &j| {
                let (p, q) = ((&t[i], &t[(i + 1) % 3]), (&t[j], &t[(j + 1) % 3]));
                length(p.0, p.1)
                    .total_cmp(&length(q.0, q.1))
                    .then(edge(p.0, p.1).cmp(&edge(q.0, q.1)))
            })
            .unwrap_or(0);
        [t[longest], t[(longest + 1) % 3], t[(longest + 2) % 3]]
    };
    let mut known: HashMap<Edge, bool> = HashMap::new();
    for _ in 0..REFINE_PASSES {
        for (_, tri) in &mut list {
            *tri = turned(tri);
        }
        let mut halved: HashSet<Edge> = HashSet::new();
        for (_, t) in &list {
            for (a, b) in [(0, 1), (1, 2), (2, 0)] {
                let e = edge(&t[a], &t[b]);
                if *known.entry(e).or_insert_with(|| too_long(&t[a], &t[b])) {
                    halved.insert(e);
                }
            }
        }
        if halved.is_empty() {
            break;
        }
        loop {
            let before = halved.len();
            for (_, t) in &list {
                let long = edge(&t[0], &t[1]);
                if !halved.contains(&long)
                    && (halved.contains(&edge(&t[1], &t[2])) || halved.contains(&edge(&t[2], &t[0])))
                {
                    halved.insert(long);
                }
            }
            if halved.len() == before {
                break;
            }
        }
        // The same middle from both sides of the edge, to the last bit.
        let middle = |a: &Vertex, b: &Vertex| {
            if key(a) <= key(b) { lerp(a, b, 0.5) } else { lerp(b, a, 0.5) }
        };
        let mut next = Vec::with_capacity(list.len() * 2);
        for (mesh, [a, b, c]) in list {
            if !halved.contains(&edge(&a, &b)) {
                next.push((mesh, [a, b, c]));
                continue;
            }
            let m = middle(&a, &b);
            for (far, near, forward) in [(b, c, true), (a, c, false)] {
                // The half on this side, halved again when its own outer edge is.
                let mut put = |x: Vertex, y: Vertex, z: Vertex| {
                    next.push((mesh, if forward { [x, y, z] } else { [x, z, y] }));
                };
                if halved.contains(&edge(&far, &near)) {
                    let n = middle(&far, &near);
                    put(m, far, n);
                    put(m, n, near);
                } else {
                    put(m, far, near);
                }
            }
        }
        list = next;
    }
    list
}

/// Lays one ribbon on what is already in `roads`. Returns the largest correction, or `None` when
/// it does not touch anything.
fn lay(ribbon: &mut Ribbon, roads: &Roads, moves: &mut Moves) -> Option<f64> {
    let mut own = Own::default();
    for (_, tri) in &ribbon.triangles {
        own.add(tri.each_ref().map(point));
    }
    // The outline it meets is a curve, and the ribbon has to follow the surface up to it. Whether
    // an edge is split depends on the edge alone, so the triangles at its two sides agree and no
    // crack opens between them.
    let too_long = |a: &Vertex, b: &Vertex| {
        let (p, q) = (point(a), point(b));
        let len = (p[0] - q[0]).hypot(p[2] - q[2]);
        let steps = (len / FINE_EDGE_M).ceil().max(1.0) as usize;
        len > FINE_EDGE_M
            && (0..=steps).any(|i| {
                let t = i as f64 / steps as f64;
                let at = std::array::from_fn(|k| p[k] + (q[k] - p[k]) * t);
                surface_over(roads, at).is_some() || own.over(at).is_some()
            })
    };
    let mut fine = refine(ribbon.triangles.clone(), too_long);
    if fine.len() == ribbon.triangles.len()
        && !fine.iter().any(|(_, t)| {
            t.iter().any(|v| {
                let p = point(v);
                surface_over(roads, p).is_some()
                    || surface_beside(roads, p).is_some()
                    || own.over(p).is_some()
            })
        })
    {
        return None;
    }

    let mut ids: HashMap<Key, usize> = HashMap::new();
    let mut at: Vec<[f64; 3]> = Vec::new();
    let mut nodes: Vec<[usize; 3]> = Vec::with_capacity(fine.len());
    for (_, tri) in &fine {
        nodes.push([0, 1, 2].map(|k| {
            *ids.entry(key(&tri[k])).or_insert_with(|| {
                at.push(point(&tri[k]));
                at.len() - 1
            })
        }));
    }
    let mut next: Vec<Vec<usize>> = vec![Vec::new(); at.len()];
    for t in &nodes {
        for (a, b) in [(t[0], t[1]), (t[1], t[2]), (t[2], t[0])] {
            if a != b && !next[a].contains(&b) {
                next[a].push(b);
                next[b].push(a);
            }
        }
    }
    // The upper part of an overlap is what the lower part is set under: its points stay where
    // they are.
    let mut held: Vec<bool> = vec![false; at.len()];
    for t in &nodes {
        if t.iter().any(|&i| own.is_top(at[i])) {
            for &i in t {
                held[i] = true;
            }
        }
    }

    // What each point on another surface has to move, carried along the ribbon from there.
    let mut by: Vec<f64> = vec![0.0; at.len()];
    let mut dist: Vec<f64> = vec![f64::INFINITY; at.len()];
    let mut heap: BinaryHeap<Reverse<(Dist, usize)>> = BinaryHeap::new();
    let mut max_m = 0.0_f64;
    for (i, &p) in at.iter().enumerate() {
        let road = surface_over(roads, p);
        let own_over = if road.is_none() { own.over(p) } else { None };
        let Some(h) = road.or(own_over) else {
            // Two ends that face each other without overlapping are one road as well.
            let Some(h) = surface_beside(roads, p) else { continue };
            by[i] = h - p[1];
            dist[i] = 0.0;
            max_m = max_m.max(by[i].abs());
            heap.push(Reverse((Dist(0.0), i)));
            continue;
        };
        let deep = [[DEEP_M, 0.0], [-DEEP_M, 0.0], [0.0, DEEP_M], [0.0, -DEEP_M]]
            .iter()
            .all(|d| {
                let (x, z) = (p[0] + d[0], p[2] + d[1]);
                match road {
                    Some(_) => surface_over(roads, [x, h, z]).is_some(),
                    None => own.covers(x, z, h),
                }
            });
        let sink = if deep { DEEP_SINK_M } else { EDGE_SINK_M };
        by[i] = h - sink - p[1];
        dist[i] = 0.0;
        max_m = max_m.max(by[i].abs());
        heap.push(Reverse((Dist(0.0), i)));
    }
    while let Some(Reverse((Dist(d), i))) = heap.pop() {
        if d > dist[i] || d > FADE_MAX_M {
            continue;
        }
        for &j in &next[i] {
            if held[j] {
                continue;
            }
            let step = (at[i][0] - at[j][0]).hypot(at[i][2] - at[j][2]);
            if d + step < dist[j] - 1e-9 {
                dist[j] = d + step;
                by[j] = by[i];
                heap.push(Reverse((Dist(d + step), j)));
            }
        }
    }
    for i in 0..at.len() {
        if dist[i] == 0.0 {
            continue;
        }
        let run = (by[i].abs() / FADE_GRADE).clamp(FADE_MIN_M, FADE_MAX_M);
        let t = (dist[i] / run).clamp(0.0, 1.0);
        by[i] *= 1.0 - t * t * (3.0 - 2.0 * t);
    }
    for _ in 0..SMOOTH_PASSES {
        let before = by.clone();
        for i in 0..at.len() {
            if dist[i] > 0.0 && dist[i] < FADE_MAX_M && !next[i].is_empty() {
                let mean = next[i].iter().map(|&j| before[j]).sum::<f64>() / next[i].len() as f64;
                by[i] = 0.5 * (before[i] + mean);
            }
        }
    }
    for (i, &p) in at.iter().enumerate() {
        if by[i].abs() > 0.002 {
            moves.add(p, by[i]);
        }
    }
    for ((_, tri), t) in fine.iter_mut().zip(&nodes) {
        for k in 0..3 {
            tri[k].pos[1] = (at[t[k]][1] + by[t[k]]) as f32;
        }
    }
    ribbon.triangles = fine;
    Some(max_m)
}

/// Lays every ribbon of `decor` on the carriageways of `built` and on the ribbons bigger than
/// itself, and takes the ground out of the way.
pub fn settle<'a>(
    decor: &mut [MeshData],
    built: impl Iterator<Item = &'a mut MeshData>,
    ground: impl Iterator<Item = &'a mut MeshData>,
) -> Settled {
    let mut ribbons = ribbons_of(decor);
    let mut out = Settled::default();
    if ribbons.is_empty() {
        return out;
    }
    let mut roads = Roads::default();
    let mut around: Vec<&mut MeshData> = Vec::new();
    for mesh in built {
        if is_carriageway(mesh) {
            roads.add(mesh);
        } else if mesh.surface_kind == SurfaceKind::Grass {
            around.push(mesh);
        }
    }
    around.extend(ground.filter(|mesh| mesh.surface_kind == SurfaceKind::Grass));

    let mut moves = Moves::default();
    let mut laid = Roads::default();
    for ribbon in &mut ribbons {
        if let Some(moved) = lay(ribbon, &roads, &mut moves) {
            out.ribbons += 1;
            out.max_m = out.max_m.max(moved);
        }
        for (_, tri) in &ribbon.triangles {
            roads.add_triangle(tri.each_ref().map(point));
            laid.add_triangle(tri.each_ref().map(point));
        }
    }
    if out.ribbons == 0 {
        return out;
    }

    let mut lists: HashMap<usize, Vec<[Vertex; 3]>> = HashMap::new();
    for ribbon in ribbons {
        for (mesh, tri) in ribbon.triangles {
            lists.entry(mesh).or_default().push(tri);
        }
    }
    for (index, mesh) in decor.iter_mut().enumerate() {
        if let Some(list) = lists.get(&index) {
            set_triangles(mesh, list);
        } else if is_beside(mesh) {
            for v in &mut mesh.vertices {
                if let Some((d, by)) = moves.near(point(v)) {
                    v.pos[1] += (by * (1.0 - d / BESIDE_M)) as f32;
                }
            }
        }
    }
    let benches = decor.iter_mut().filter(|mesh| mesh.name.contains("decor_bench"));
    for mesh in around.into_iter().chain(benches) {
        for v in &mut mesh.vertices {
            let p = point(v);
            if moves.near(p).is_none() {
                continue;
            }
            let lowest = [[0.0, 0.0], [0.6, 0.0], [-0.6, 0.0], [0.0, 0.6], [0.0, -0.6]]
                .iter()
                .filter_map(|d| surface_over(&laid, [p[0] + d[0], p[1], p[2] + d[1]]))
                .min_by(f64::total_cmp);
            if let Some(h) = lowest {
                v.pos[1] = v.pos[1].min((h - GROUND_UNDER_M) as f32);
            }
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use terracorsa_road_solver::MeshMaterial;

    /// A road along x of 6 m, in slices of 3 m, at the height `y(x)`.
    fn road(name: &str, kind: SurfaceKind, x0: f64, x1: f64, z: f64, y: impl Fn(f64) -> f64) -> MeshData {
        let mut mesh = MeshData::new(name, "road", kind, MeshMaterial::Asphalt, true);
        let n = ((x1 - x0) / 3.0).round() as usize;
        for i in 0..=n {
            let x = x0 + (x1 - x0) * i as f64 / n as f64;
            for side in [-3.0, 3.0] {
                mesh.vertices.push(Vertex {
                    pos: [x as f32, y(x) as f32, (z + side) as f32],
                    normal: [0.0, 1.0, 0.0],
                    uv: [0.0, 0.0],
                });
            }
            if i > 0 {
                let b = (2 * i) as u32;
                mesh.indices.extend([b - 2, b - 1, b, b - 1, b + 1, b]);
            }
        }
        mesh
    }

    fn top(meshes: &[&MeshData], x: f64, z: f64) -> f64 {
        let mut roads = Roads::default();
        meshes.iter().for_each(|m| roads.add(m));
        roads.heights(x, z).max_by(f64::total_cmp).expect("asfalto")
    }

    #[test]
    fn a_ribbon_half_a_metre_high_meets_the_road_it_continues_without_a_step() {
        let mut built = vec![road("1ROAD_core_asphalt_t0_0_0", SurfaceKind::Road, 0.0, 60.0, 0.0, |_| 10.0)];
        let mut decor = vec![road("1ROAD_decor_asphalt_0_0", SurfaceKind::Road, 57.0, 200.0, 0.0, |_| 10.5)];
        let done = settle(&mut decor, built.iter_mut(), std::iter::empty());
        assert_eq!(done.ribbons, 1);
        assert!((done.max_m - 0.5).abs() < 0.06, "{done:?}");
        let mut last = 10.0;
        for i in 0..1400 {
            let y = top(&[&built[0], &decor[0]], 50.0 + 0.1 * f64::from(i), 0.7);
            assert!((y - last).abs() < 0.013, "escalón de {:.3} m a x {}", y - last, 50.0 + 0.1 * f64::from(i));
            last = y;
        }
        assert!((last - 10.5).abs() < 0.01, "lejos de la unión conserva su altura");
    }

    #[test]
    fn two_ends_that_only_face_each_other_meet_at_one_height() {
        let mut decor = vec![
            road("1ROAD_decor_asphalt_0_0", SurfaceKind::Road, 0.0, 300.0, 0.0, |_| 5.0),
            road("1ROAD_decor_asphalt_1_0", SurfaceKind::Road, 300.5, 390.5, 0.0, |_| 5.3),
        ];
        assert_eq!(settle(&mut decor, std::iter::empty(), std::iter::empty()).ribbons, 1);
        assert!((top(&[&decor[1]], 300.6, 0.0) - 5.0).abs() < 0.02);
        assert!((top(&[&decor[1]], 380.0, 0.0) - 5.3).abs() < 0.01);
    }

    #[test]
    fn refining_a_ribbon_leaves_no_loose_corner() {
        let mesh = road("1ROAD_decor_asphalt_0_0", SurfaceKind::Road, 0.0, 60.0, 0.0, |_| 1.0);
        let list: Vec<(usize, [Vertex; 3])> = triangles(&mesh).map(|t| (0, t)).collect();
        let near = |v: &Vertex| (point(v)[0] - 20.0).abs() < 1.0;
        let fine = refine(list, |a, b| {
            let (p, q) = (point(a), point(b));
            (p[0] - q[0]).hypot(p[2] - q[2]) > FINE_EDGE_M && (near(a) || near(b))
        });
        assert!((40..4000).contains(&fine.len()), "{}", fine.len());
        let area: f64 = fine.iter().map(|(_, t)| plan_area(t)).sum();
        assert!((area - 360.0).abs() < 1e-3, "sin huecos ni solapes: {area}");
        // Every edge is shared by two triangles or lies on the outline of the road.
        let mut uses: HashMap<(Key, Key), usize> = HashMap::new();
        for (_, t) in &fine {
            for k in 0..3 {
                let (a, b) = (key(&t[k]), key(&t[(k + 1) % 3]));
                *uses.entry((a.min(b), a.max(b))).or_default() += 1;
            }
        }
        for ((a, b), n) in uses {
            let outline = (a[2] == b[2] && a[2].abs() == 300) || (a[0] == b[0] && (a[0] == 0 || a[0] == 6000));
            assert!(n == 2 || (n == 1 && outline), "{a:?} {b:?} {n}");
        }
    }

    #[test]
    fn the_smaller_ribbon_settles_on_the_bigger_one_and_a_bridge_keeps_its_level() {
        let mut decor = vec![
            road("1DIRT_decor_dirt_0_0", SurfaceKind::Dirt, 0.0, 60.0, 0.0, |_| 5.4),
            road("1ROAD_decor_asphalt_0_0", SurfaceKind::Road, 58.0, 400.0, 0.0, |_| 5.0),
            road("1ROAD_decor_asphalt_1_0", SurfaceKind::Road, 390.0, 420.0, 0.0, |_| 9.0),
        ];
        let done = settle(&mut decor, std::iter::empty(), std::iter::empty());
        assert_eq!(done.ribbons, 1);
        assert!((top(&[&decor[1]], 100.0, 0.0) - 5.0).abs() < 1e-3, "la grande no se mueve");
        assert!(top(&[&decor[0]], 59.0, 0.0) < 5.0, "la pequeña queda bajo ella");
        assert!((top(&[&decor[2]], 395.0, 0.0) - 9.0).abs() < 1e-3, "un paso elevado no es una unión");
    }

    /// A strip whose sections are `(x, y, z_left, z_right)`: level across, two triangles a slice.
    fn strip(name: &str, kind: SurfaceKind, sections: &[(f64, f64, f64, f64)]) -> MeshData {
        let mut mesh = MeshData::new(name, "road", kind, MeshMaterial::Asphalt, true);
        for &(x, y, zl, zr) in sections {
            for z in [zl, zr] {
                mesh.vertices.push(Vertex {
                    pos: [x as f32, y as f32, z as f32],
                    normal: [0.0, 1.0, 0.0],
                    uv: [0.0, 0.0],
                });
            }
        }
        for i in 1..sections.len() {
            let b = (2 * i) as u32;
            mesh.indices.extend([b - 2, b - 1, b, b - 1, b + 1, b]);
        }
        mesh
    }

    #[test]
    fn a_ribbon_standing_over_itself_is_settled_on_its_own_higher_part() {
        // One ribbon in two meshes: two ways leaving the same edge, one running over the other.
        let mut decor = vec![
            strip(
                "1ROAD_decor_asphalt_0_0",
                SurfaceKind::Road,
                &[
                    (0.0, 10.0, -3.0, 3.0),
                    (30.0, 10.0, -3.0, 3.0),
                    (90.0, 10.0, -3.0, 3.0),
                    (150.0, 10.0, -3.0, 3.0),
                    (210.0, 10.0, -3.0, 3.0),
                ],
            ),
            strip(
                "1ROAD_decor_asphalt_1_0",
                SurfaceKind::Road,
                &[(0.0, 10.0, -3.0, 3.0), (6.0, 10.3, 2.0, 8.0), (18.0, 10.3, 2.0, 8.0)],
            ),
        ];
        let done = settle(&mut decor, std::iter::empty(), std::iter::empty());
        assert_eq!(done.ribbons, 1);
        assert!((top(&[&decor[1]], 10.0, 5.0) - 10.3).abs() < 1e-3, "la parte alta no se mueve");
        // Walking from the lower stretch into the overlap, what a wheel meets does not break.
        let mut last = top(&[&decor[0], &decor[1]], 10.0, 0.0);
        for i in 1..80 {
            let z = 0.05 * f64::from(i);
            let y = top(&[&decor[0], &decor[1]], 10.0, z);
            assert!((y - last).abs() < 0.03, "escalón de {:.3} m a z {:.2}", y - last, z);
            last = y;
        }
        // Far from the overlap the lower way keeps its own ground.
        assert!((top(&[&decor[0]], 190.0, 0.0) - 10.0).abs() < 0.02);
    }

    #[test]
    fn the_ground_never_shows_through_a_lowered_ribbon() {
        let mut built = vec![
            road("1ROAD_core_asphalt_t0_0_0", SurfaceKind::Road, 0.0, 60.0, 0.0, |_| 10.0),
            road("1GRASS_tile_0_0", SurfaceKind::Grass, 60.0, 120.0, 0.0, |_| 10.3),
        ];
        let mut decor = vec![road("1ROAD_decor_asphalt_0_0", SurfaceKind::Road, 57.0, 200.0, 0.0, |_| 10.4)];
        settle(&mut decor, built.iter_mut(), std::iter::empty());
        let (grass, ribbon) = (top(&[&built[1]], 62.0, 0.0), top(&[&decor[0]], 62.0, 0.0));
        assert!(grass < ribbon - 0.02, "hierba a {grass:.2} sobre la cinta a {ribbon:.2}");
    }
}
