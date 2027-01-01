// SPDX-License-Identifier: AGPL-3.0-or-later

//! Levels the streets of an open area where they leave one another.
//!
//! An open area has no stage for its streets to be graded against (see [`crate::junction_grade`]).
//! Every way keeps the height the ground gives it, and two ways that leave a node at a sharp angle
//! run over each other for tens of metres at two heights: where their paving parts, the difference
//! stands as a wall at the tip of the fork, in the middle of the road.
//!
//! Here the ways are put in order, the through roads first. Each one takes the surface of the ones
//! before it for as long as the two carriageways overlap, and then eases back to its own height.
//! Only what differs is changed: a street that already leaves level keeps its profile untouched.

use std::cmp::Reverse;
use std::collections::{BTreeMap, BTreeSet, HashMap};
use std::ops::{Add, Sub};

use crate::cross_section::carriageway_offset;
use crate::elevation_solver::ElevationSolution;
use crate::graph::{RoadEdge, RoadGraph};
use crate::junction_grade::back_to_ground;
use crate::mesh_gen::{give_way_rank, smooth_profile_by_distance};
use crate::surface::heights::chain_banks;
use crate::types::{Point2, Point3, TerrainSampler};

/// Standard deviation (m) of the smoothing the drawn profile of a way gets.
const PROFILE_SIGMA_M: f64 = 8.0;
/// Shortest distance (m) between two points of a profile.
const SPACING_M: f64 = 1.0;
/// Alignment (cosine) from which a way is the continuation of another one through a node.
const CARRIES_ON: f64 = 0.7;
/// Gap (m) between two pavings that leave side by side up to which they are still level: the
/// asphalt of the fork fills it.
const FORK_GAP_M: f64 = 2.5;
/// Largest difference (m) at a junction that is left alone: the blend of the junction takes it.
const LEFT_ALONE_M: f64 = 0.04;
/// Radius (m) of the vertical curves a street goes back to its own height with, and the shortest
/// stretch and the metres per metre of difference it does it in.
const CURVE_KV_M: f64 = 70.0;
const MIN_EASE_M: f64 = 10.0;
const EASE_PER_M: f64 = 15.0;
/// Alignment (cosine) from which two roads run side by side.
const SIDE_BY_SIDE: f64 = 0.95;
/// Difference (m) up to which they are one paving in two lanes: over it there is a wall between
/// two streets.
const SIDE_LEVEL_M: f64 = 1.2;
/// The same in the first metres of a fork, where an island at most stands between the two arms and
/// a car crosses from one to the other.
const FORK_LEVEL_M: f64 = 2.5;
const FORK_M: f64 = 60.0;
/// Gap (m) up to which two pavings touch.
const TOUCHING_M: f64 = 0.3;
/// Spacing (m) of the points of a street put back on its ground.
const STEP_M: f64 = 2.0;
/// Cell (m) of the index of the roads already laid.
const BESIDE_CELL_M: f64 = 16.0;
/// How far (m) past the end of a road its surface still counts.
const PAST_END_M: f64 = 0.5;
/// How far (m) from a junction two roads are still followed as leaving it together.
const TOGETHER_M: f64 = 120.0;

/// A run of ways that carry on into one another, with the surface it is drawn with.
pub(crate) struct Road {
    pub points: Vec<Point2>,
    pub heights: Vec<f64>,
    pub banks: Vec<f64>,
    /// Half of the paving (m) at each point.
    pub halves: Vec<f64>,
    pub oneway: bool,
    stations: Vec<f64>,
}

/// The surface of a road beside a point.
struct Beside {
    height: f64,
    /// From the point to the foot on the line.
    to_foot: Point2,
    half: f64,
    direction: Point2,
}

impl Road {
    pub fn new(
        points: Vec<Point2>,
        heights: Vec<f64>,
        banks: Vec<f64>,
        halves: Vec<f64>,
        oneway: bool,
    ) -> Self {
        let mut stations = vec![0.0; points.len()];
        for i in 1..points.len() {
            stations[i] = stations[i - 1] + points[i].dist(points[i - 1]);
        }
        Self { points, heights, banks, halves, oneway, stations }
    }

    fn nearest_point(&self, p: Point2) -> usize {
        (0..self.points.len())
            .min_by(|&a, &b| self.points[a].dist_sq(p).total_cmp(&self.points[b].dist_sq(p)))
            .unwrap_or(0)
    }

    /// The foot of `p` on the segments within `reach` metres of the point `from` along the road,
    /// or `None` past the end of it.
    fn beside(&self, p: Point2, from: usize, reach: f64) -> Option<Beside> {
        let near = |i: usize| (self.stations[i] - self.stations[from]).abs() <= reach;
        let (mut lo, mut hi) = (from, from);
        while lo > 0 && near(lo) {
            lo -= 1;
        }
        while hi + 1 < self.points.len() && near(hi) {
            hi += 1;
        }
        let mut best: Option<(f64, usize, f64, f64)> = None;
        for i in lo..hi {
            let (a, b) = (self.points[i], self.points[i + 1]);
            let along = b.sub(a);
            let open = p.sub(a).dot(along) / along.dot(along).max(1e-12);
            let t = open.clamp(0.0, 1.0);
            let out = p.dist_sq(a.lerp(b, t));
            if best.is_none_or(|b| out < b.0) {
                best = Some((out, i, t, (open - t) * along.norm()));
            }
        }
        let (_, i, t, past) = best?;
        if (i == 0 && past < -PAST_END_M) || (i + 2 == self.points.len() && past > PAST_END_M) {
            return None;
        }
        let mix = |v: &[f64]| v[i] * (1.0 - t) + v[i + 1] * t;
        let (a, b) = (self.points[i], self.points[i + 1]);
        let direction = b.sub(a).normalized();
        let half = mix(&self.halves);
        let to_foot = a.lerp(b, t).sub(p);
        let lat = direction.cross(to_foot.scale(-1.0)).clamp(-half, half);
        let section = carriageway_offset(mix(&self.banks), self.oneway, lat);
        Some(Beside { height: mix(&self.heights) + section, to_foot, half, direction })
    }

    /// Whether the road ends at its point `i`.
    fn ends_at(&self, i: usize) -> bool {
        let last = self.points.len() - 1;
        (i == 0 || i == last) && self.points[0].dist(self.points[last]) > SPACING_M
    }

    fn direction_at(&self, i: usize) -> Point2 {
        let (a, b) = (i.saturating_sub(1), (i + 1).min(self.points.len() - 1));
        self.points[b].sub(self.points[a]).normalized()
    }

    /// What the point `i` has to move for this road to lie on the surface of `other` there, or
    /// `None` once the two pavings have parted. `walked` is the distance (m) from the junction,
    /// which is the point `node` of `other`.
    fn miss(&self, i: usize, other: &Road, node: usize, walked: f64) -> Option<f64> {
        let p = self.points[i];
        // Only the metres of the other road that leave the junction with this one: the far leg of
        // a hairpin passes beside it at another level.
        let reach = 1.2 * walked + 10.0;
        let foot = other.beside(p, node, reach)?;
        let direction = self.direction_at(i);
        let alike = direction.dot(foot.direction).abs();
        let gap = foot.to_foot.norm() - foot.half - self.halves[i];
        // A road that ends against the side of this one does not tilt it across.
        let ends_across = other.ends_at(node) && alike < CARRIES_ON;
        if walked > TOGETHER_M || gap > FORK_GAP_M * alike || ends_across {
            return None;
        }
        // The two surfaces have to meet on the side of this road that looks at the other one.
        let lat = direction.cross(foot.to_foot).clamp(-self.halves[i], self.halves[i]);
        let facing = p.add(direction.perp().scale(lat));
        let theirs = other.beside(facing, node, reach)?.height;
        let ours = self.heights[i] + carriageway_offset(self.banks[i], self.oneway, lat);
        // Pavings that overlap are level whatever it takes. With a strip between them they are two
        // lanes of one road up to a point, and past it the two legs of a street up a hill.
        let miss = theirs - ours;
        let level = if walked > 0.0 && walked < FORK_M { FORK_LEVEL_M } else { SIDE_LEVEL_M };
        (gap < TOUCHING_M || miss.abs() < level).then_some(miss)
    }
}

/// The points of the roads already laid, to find the ones that run beside another.
#[derive(Default)]
struct Laid(HashMap<(i32, i32), Vec<(usize, usize)>>);

impl Laid {
    fn cell(p: Point2) -> (i32, i32) {
        ((p.x / BESIDE_CELL_M).floor() as i32, (p.z / BESIDE_CELL_M).floor() as i32)
    }

    fn add(&mut self, id: usize, road: &Road) {
        for (i, &p) in road.points.iter().enumerate() {
            self.0.entry(Self::cell(p)).or_default().push((id, i));
        }
    }

    /// The nearest point of each road round `p`, the most important road first.
    fn round(&self, p: Point2, roads: &[Road]) -> BTreeMap<usize, usize> {
        let mut near: BTreeMap<usize, usize> = BTreeMap::new();
        let (cx, cz) = Self::cell(p);
        for x in cx - 1..=cx + 1 {
            for z in cz - 1..=cz + 1 {
                for &(id, i) in self.0.get(&(x, z)).into_iter().flatten() {
                    let line = &roads[id].points;
                    let best = near.entry(id).or_insert(i);
                    if line[i].dist_sq(p) < line[*best].dist_sq(p) {
                        *best = i;
                    }
                }
            }
        }
        near
    }
}

/// Length (m) a difference of `miss` metres is eased off in.
fn ease_length(miss: f64) -> f64 {
    MIN_EASE_M.max(EASE_PER_M * miss.abs()).max((6.0 * miss.abs() * CURVE_KV_M).sqrt())
}

/// 1 at 0, 0 from 1 on, level at both ends.
fn fall(t: f64) -> f64 {
    let t = t.clamp(0.0, 1.0);
    1.0 - t * t * (3.0 - 2.0 * t)
}

/// Spreads the differences known at some points over the rest of the road, easing each one off
/// before it reaches the next.
fn spread(known: &[Option<f64>], stations: &[f64]) -> Vec<f64> {
    let set: Vec<usize> = (0..known.len()).filter(|&i| known[i].is_some()).collect();
    let value = |i: usize| known[i].unwrap_or(0.0);
    let from = |i: usize, s: f64, room: f64| {
        value(i) * fall((s - stations[i]).abs() / ease_length(value(i)).min(room))
    };
    (0..known.len())
        .map(|i| {
            if let Some(v) = known[i] {
                return v;
            }
            let next = set.partition_point(|&k| k < i);
            let before = next.checked_sub(1).map(|k| set[k]);
            let after = set.get(next).copied();
            let room = match (before, after) {
                (Some(a), Some(b)) => (stations[b] - stations[a]).max(1e-6),
                _ => f64::INFINITY,
            };
            before.map_or(0.0, |k| from(k, stations[i], room))
                + after.map_or(0.0, |k| from(k, stations[i], room))
        })
        .collect()
}

/// One way of a run, and whether the run goes along it from its first node to its last.
type Leg = (usize, bool);

/// The ways of `streets` in runs that carry straight on through their nodes.
fn runs(graph: &RoadGraph, streets: &BTreeSet<usize>, rings: &BTreeSet<u64>) -> Vec<Vec<Leg>> {
    let mut at: BTreeMap<u64, Vec<usize>> = BTreeMap::new();
    for &idx in streets {
        let edge = &graph.edges[idx];
        at.entry(edge.from_node).or_default().push(idx);
        if edge.to_node != edge.from_node {
            at.entry(edge.to_node).or_default().push(idx);
        }
    }
    let leaving = |edge: &RoadEdge, node: u64| -> Point2 {
        let pts = &edge.points;
        if edge.from_node == node {
            pts[1].sub(pts[0]).normalized()
        } else {
            pts[pts.len() - 2].sub(pts[pts.len() - 1]).normalized()
        }
    };
    let ring = |edge: &RoadEdge| rings.contains(&edge.way_id);
    // The way that carries on from `idx` through `node`, seen from `idx`.
    let carries_on = |idx: usize, node: u64| -> Option<usize> {
        let edge = &graph.edges[idx];
        let back = leaving(edge, node);
        at.get(&node)?
            .iter()
            .copied()
            .filter(|&k| k != idx)
            .filter(|&k| {
                let other = &graph.edges[k];
                ring(other) == ring(edge) && other.kind == edge.kind && other.oneway == edge.oneway
            })
            .map(|k| (-back.dot(leaving(&graph.edges[k], node)), k))
            .filter(|&(align, k)| align > CARRIES_ON || (ring(edge) && ring(&graph.edges[k])))
            .max_by(|a, b| a.0.total_cmp(&b.0).then(b.1.cmp(&a.1)))
            .map(|(_, k)| k)
    };
    let mut left = streets.clone();
    let mut out = Vec::new();
    while let Some(first) = left.pop_first() {
        let mut run = vec![(first, true)];
        for ahead in [true, false] {
            loop {
                let (idx, forward) = if ahead { run[run.len() - 1] } else { run[0] };
                let edge = &graph.edges[idx];
                let node = if forward == ahead { edge.to_node } else { edge.from_node };
                // Both have to choose each other: at a fork only one arm carries on.
                let Some(next) = carries_on(idx, node).filter(|k| {
                    left.contains(k) && carries_on(*k, node) == Some(idx)
                }) else {
                    break;
                };
                left.remove(&next);
                let starts_here = graph.edges[next].from_node == node;
                if ahead {
                    run.push((next, starts_here));
                } else {
                    run.insert(0, (next, !starts_here));
                }
            }
        }
        out.push(run);
    }
    out
}

/// The solved profile of a way as it is drawn: points a metre apart at least, smoothed.
fn drawn_profile(solved: &[Point3]) -> Vec<Point3> {
    let mut out: Vec<Point3> = Vec::with_capacity(solved.len());
    for (i, p) in solved.iter().enumerate() {
        if out.last().is_none_or(|q| q.xz().dist(p.xz()) >= SPACING_M) {
            out.push(*p);
        } else if i + 1 == solved.len() {
            if out.len() > 1 {
                out.pop();
            }
            out.push(*p);
        }
    }
    let mut stations = vec![0.0; out.len()];
    for i in 1..out.len() {
        stations[i] = stations[i - 1] + out[i].xz().dist(out[i - 1].xz());
    }
    let mut heights: Vec<f64> = out.iter().map(|p| p.y).collect();
    smooth_profile_by_distance(&mut heights, &stations, PROFILE_SIGMA_M, &[]);
    for (p, y) in out.iter_mut().zip(heights) {
        p.y = y;
    }
    out
}

/// The streets of an open area that take part: every carriageway on the ground but the way the car
/// starts on and the ones of `keep`, whose nodes are added to `held`.
fn streets_of(
    graph: &RoadGraph,
    spawn_ways: &BTreeSet<usize>,
    keep: &BTreeSet<usize>,
    elevation: &ElevationSolution,
    held: &mut BTreeSet<u64>,
) -> BTreeSet<usize> {
    let mut streets = BTreeSet::new();
    for edge in graph.edges.iter().filter(|e| e.kind.is_drivable()) {
        if spawn_ways.contains(&edge.idx) {
            continue;
        }
        let solved = elevation.edge_points.get(edge.idx).map_or(0, Vec::len);
        if keep.contains(&edge.idx) || edge.points.len() < 2 || solved < 2 {
            held.extend([edge.from_node, edge.to_node]);
        } else {
            streets.insert(edge.idx);
        }
    }
    streets
}

/// Puts back on the ground the streets of an open area that climb more than the solver lets them.
///
/// The solver caps the grade of a street, and up a steep hill the profile runs at the cap while the
/// ground goes its own way: a track ended up eighteen metres in the air. The nodes on such a climb
/// move with it, and what the other streets of the node miss by is eased off along them.
pub(crate) fn follow_ground(
    graph: &RoadGraph,
    spawn_ways: &BTreeSet<usize>,
    keep: &BTreeSet<usize>,
    ground: &dyn TerrainSampler,
    elevation: &mut ElevationSolution,
) {
    let mut held: BTreeSet<u64> = BTreeSet::new();
    let streets = streets_of(graph, spawn_ways, keep, elevation, &mut held);
    for &idx in spawn_ways {
        held.extend([graph.edges[idx].from_node, graph.edges[idx].to_node]);
    }
    struct Climb {
        points: Vec<Point3>,
        stations: Vec<f64>,
        /// What each point has to move.
        moves: Vec<f64>,
    }
    let mut climbs: BTreeMap<usize, Climb> = BTreeMap::new();
    // What a node has to move: the most any of its streets asks for.
    let mut nodes: BTreeMap<u64, f64> = BTreeMap::new();
    for &idx in &streets {
        let edge = &graph.edges[idx];
        let mut points: Vec<Point3> = Vec::new();
        for w in elevation.edge_points[idx].windows(2) {
            let pieces = (w[0].xz().dist(w[1].xz()) / STEP_M).ceil().max(1.0) as usize;
            points.extend((0..pieces).map(|k| {
                let t = k as f64 / pieces as f64;
                let p = w[0].xz().lerp(w[1].xz(), t);
                Point3::new(p.x, w[0].y + (w[1].y - w[0].y) * t, p.z)
            }));
        }
        points.extend(elevation.edge_points[idx].last().copied());
        let flat: Vec<Point2> = points.iter().map(|p| p.xz()).collect();
        let solved: Vec<f64> = points.iter().map(|p| p.y).collect();
        let mut stations = vec![0.0; flat.len()];
        for i in 1..flat.len() {
            stations[i] = stations[i - 1] + flat[i].dist(flat[i - 1]);
        }
        let back = back_to_ground(&solved, &flat, &stations, ground);
        for (node, at) in [(edge.from_node, 0), (edge.to_node, back.len() - 1)] {
            let asked = back[at].0 * back[at].1;
            let most = nodes.entry(node).or_insert(0.0);
            if !held.contains(&node) && asked.abs() > most.abs() {
                *most = asked;
            }
        }
        let moves = back.iter().map(|(apart, share)| apart * share).collect();
        climbs.insert(idx, Climb { points, stations, moves });
    }
    for (idx, mut climb) in climbs {
        let edge = &graph.edges[idx];
        let last = climb.moves.len() - 1;
        let total = climb.stations[last];
        let (from, to) = (nodes[&edge.from_node], nodes[&edge.to_node]);
        let (at_from, at_to) = (from - climb.moves[0], to - climb.moves[last]);
        for (m, s) in climb.moves.iter_mut().zip(&climb.stations) {
            *m += at_from * fall(s / ease_length(at_from).min(total.max(1e-6)))
                + at_to * fall((total - s) / ease_length(at_to).min(total.max(1e-6)));
        }
        if climb.moves.iter().all(|m| m.abs() < 1e-3) {
            continue;
        }
        for (p, m) in climb.points.iter_mut().zip(&climb.moves) {
            p.y += m;
        }
        elevation.edge_points[idx] = climb.points;
    }
    for (node, moved) in nodes {
        if let Some(y) = elevation.node_elevations.get_mut(&node) {
            *y += moved;
        }
    }
}

/// Levels the forks of the streets of an open area.
///
/// `spawn` is the way the car starts on, already drawn along the line of the AI: the rest bend to
/// it, and its ways, `spawn_ways`, are left alone. `keep` are the ways that keep the height they
/// were solved with.
pub(crate) fn level_forks(
    graph: &RoadGraph,
    spawn: Option<Road>,
    spawn_ways: &BTreeSet<usize>,
    keep: &BTreeSet<usize>,
    rings: &BTreeSet<u64>,
    elevation: &mut ElevationSolution,
) {
    let mut roads: Vec<Road> = Vec::new();
    // Where the roads already laid pass each node: the road and the point of it.
    let mut laid: BTreeMap<u64, Vec<(usize, usize)>> = BTreeMap::new();
    let mut held: BTreeSet<u64> = BTreeSet::new();
    let mut index = Laid::default();
    if let Some(road) = spawn {
        for &idx in spawn_ways {
            for node in [graph.edges[idx].from_node, graph.edges[idx].to_node] {
                if let Some(at) = graph.nodes.get(&node) {
                    laid.insert(node, vec![(0, road.nearest_point(at.pos))]);
                }
            }
        }
        index.add(0, &road);
        roads.push(road);
    }
    let streets = streets_of(graph, spawn_ways, keep, elevation, &mut held);

    let mut order = runs(graph, &streets, rings);
    order.sort_by_key(|run| {
        let edge = &graph.edges[run[0].0];
        let length: f64 = run.iter().map(|leg| graph.edges[leg.0].length_m).sum();
        (
            !rings.contains(&edge.way_id),
            Reverse(give_way_rank(edge.kind)),
            Reverse((length * 1000.0) as u64),
            run[0].0,
        )
    });

    for run in order {
        // The points of the run, the stretch of them each way has, and the nodes on them.
        let (mut line, mut halves): (Vec<Point3>, Vec<f64>) = (Vec::new(), Vec::new());
        let mut stretches: Vec<(Leg, usize, usize)> = Vec::new();
        let mut nodes: Vec<(u64, usize)> = Vec::new();
        for &(idx, forward) in &run {
            let edge = &graph.edges[idx];
            let mut points = drawn_profile(&elevation.edge_points[idx]);
            let mut ends = [edge.from_node, edge.to_node];
            if !forward {
                points.reverse();
                ends.reverse();
            }
            let first = line.len().saturating_sub(1);
            if line.is_empty() {
                nodes.push((ends[0], 0));
            }
            line.extend(points.iter().skip(usize::from(!line.is_empty())));
            halves.resize(line.len(), 0.5 * f64::from(edge.width_m));
            nodes.push((ends[1], line.len() - 1));
            stretches.push(((idx, forward), first, line.len() - 1));
        }
        let flat: Vec<[f64; 2]> = line.iter().map(|p| [p.x, p.z]).collect();
        let edge = &graph.edges[run[0].0];
        let closed = nodes[0].0 == nodes[nodes.len() - 1].0 && line.len() > 3;
        let banks = chain_banks(&flat, edge.kind, closed);
        let mut road = Road::new(
            line.iter().map(|p| p.xz()).collect(),
            line.iter().map(|p| p.y).collect(),
            banks,
            halves,
            edge.oneway && run.iter().all(|leg| leg.1),
        );

        let mut known: Vec<Option<f64>> = vec![None; line.len()];
        for &(node, at) in &nodes {
            for &(other, there) in laid.get(&node).into_iter().flatten() {
                let mut found: Vec<(usize, f64)> = Vec::new();
                let mut look = |i: usize| -> bool {
                    let walked = (road.stations[i] - road.stations[at]).abs();
                    let miss = road.miss(i, &roads[other], there, walked);
                    found.extend(miss.map(|m| (i, m)));
                    miss.is_some()
                };
                let _ = (at..line.len()).all(&mut look);
                let _ = (0..at).rev().all(&mut look);
                if found.iter().any(|f| f.1.abs() > LEFT_ALONE_M) {
                    for (i, miss) in found {
                        known[i].get_or_insert(miss);
                    }
                }
                // Level enough: what the road takes elsewhere is eased off before it gets here.
                known[at].get_or_insert(0.0);
            }
            if held.contains(&node) {
                known[at] = Some(0.0);
            }
        }
        // The two carriageways of an avenue may reach every crossing by nodes of their own: what
        // runs beside a road, a strip of asphalt away, is level with it all the same.
        for i in 0..line.len() {
            if known[i].is_some() {
                continue;
            }
            known[i] = index.round(road.points[i], &roads).into_iter().find_map(|(id, at)| {
                let along = road.direction_at(i).dot(roads[id].direction_at(at)).abs();
                let miss = road.miss(i, &roads[id], at, 0.0).filter(|_| along > SIDE_BY_SIDE)?;
                (miss.abs() > LEFT_ALONE_M).then_some(miss)
            });
        }
        if known.iter().flatten().any(|m| *m != 0.0) {
            if closed {
                // The first point and the last are the same one.
                let (first, last) = (known[0], known[line.len() - 1]);
                let both = first.or(last).or(Some(0.0));
                known[0] = both;
                known[line.len() - 1] = both;
            }
            let moved = spread(&known, &road.stations);
            for (y, m) in road.heights.iter_mut().zip(&moved) {
                *y += m;
            }
            for ((idx, forward), lo, hi) in stretches {
                if moved[lo..=hi].iter().all(|m| m.abs() < 1e-3) {
                    continue;
                }
                let mut points: Vec<Point3> = (lo..=hi)
                    .map(|i| Point3::new(line[i].x, road.heights[i], line[i].z))
                    .collect();
                if !forward {
                    points.reverse();
                }
                elevation.edge_points[idx] = points;
                elevation.graded.insert(idx);
            }
            for &(node, at) in &nodes {
                if !laid.contains_key(&node) && !held.contains(&node) {
                    elevation.node_elevations.insert(node, road.heights[at]);
                }
            }
        }
        for (node, at) in nodes {
            let here = laid.entry(node).or_default();
            here.push((roads.len(), at));
        }
        index.add(roads.len(), &road);
        roads.push(road);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::elevation_solver::{ElevationSolver, ElevationSolverConfig};
    use crate::graph::TrackMode;
    use crate::junction_grade::grade_joining_streets;
    use crate::types::{
        BridgeStructure, HighwayKind, RoadInput, RoadSurfaceType, TerrainSampler,
    };

    /// Ground whose height only depends on `x`.
    struct Ground(fn(f64) -> f64);

    impl TerrainSampler for Ground {
        fn sample_height(&self, x: f64, _z: f64) -> f64 {
            (self.0)(x)
        }
    }

    fn road(id: u64, kind: HighwayKind, nodes: &[(u64, f64, f64)]) -> RoadInput {
        RoadInput {
            id,
            name: None,
            kind,
            surface: RoadSurfaceType::Asphalt,
            lanes: 2,
            width_m: Some(7.0),
            oneway: false,
            bridge: false,
            bridge_structure: BridgeStructure::Unspecified,
            tunnel: false,
            layer: 0,
            node_ids: nodes.iter().map(|n| n.0).collect(),
            points: nodes.iter().map(|n| Point2::new(n.1, n.2)).collect(),
        }
    }

    /// The network before and after its forks are levelled. The car starts on a road far away.
    fn levelled(
        mut roads: Vec<RoadInput>,
        ground: Ground,
    ) -> (RoadGraph, ElevationSolution, ElevationSolution) {
        let far = [(900, -3000.0, 0.0), (901, -3000.0, 2000.0)];
        roads.push(road(90, HighwayKind::Primary, &far));
        let graph = RoadGraph::from_roads(&roads).expect("graph");
        let solved = graph.solve_mode(&TrackMode::FreeRoam).expect("open area");
        let before = ElevationSolver::new(ElevationSolverConfig::default())
            .solve(&graph, &ground)
            .expect("elevation");
        let mut after = before.clone();
        grade_joining_streets(&graph, &solved, &BTreeSet::new(), &ground, &mut after);
        (graph, before, after)
    }

    const MAIN: [(u64, f64, f64); 3] = [(1, 0.0, 0.0), (2, 0.0, 150.0), (3, 0.0, 400.0)];

    /// A street that leaves the main road at eleven degrees over ground that drops beside it.
    fn fork() -> Vec<RoadInput> {
        let side = [(2, 0.0, 150.0), (10, 12.0, 210.0), (11, 30.0, 270.0), (12, 90.0, 330.0)];
        vec![
            road(1, HighwayKind::Secondary, &MAIN),
            road(2, HighwayKind::Residential, &side),
        ]
    }

    fn bank_beside(x: f64) -> f64 {
        100.0 - (x - 3.0).clamp(0.0, 6.0) * 0.5
    }

    fn points_of(graph: &RoadGraph, elevation: &ElevationSolution, way: u64) -> Vec<Point3> {
        graph
            .edges
            .iter()
            .filter(|e| e.way_id == way)
            .flat_map(|e| elevation.edge_points[e.idx].iter().copied())
            .collect()
    }

    /// Largest difference with the main road, level at 100 m, while the pavings overlap.
    fn wall_at_the_tip(points: &[Point3]) -> f64 {
        points
            .iter()
            .filter(|p| p.x > 0.5 && p.x < 7.5)
            .map(|p| (p.y - 100.0).abs())
            .fold(0.0, f64::max)
    }

    #[test]
    fn two_ways_that_part_at_a_sharp_angle_are_level_until_they_are_apart() {
        let (graph, before, after) = levelled(fork(), Ground(bank_beside));
        let (was, now) = (points_of(&graph, &before, 2), points_of(&graph, &after, 2));
        assert!(wall_at_the_tip(&was) > 0.8, "no wall in the scene: {}", wall_at_the_tip(&was));
        assert!(wall_at_the_tip(&now) < 0.2, "{}", wall_at_the_tip(&now));
        // Back on its own ground further on, and never as a step.
        let end = |v: &[Point3]| v.iter().find(|p| p.x > 85.0).expect("end").y;
        assert!((end(&was) - end(&now)).abs() < 0.02, "{} {}", end(&was), end(&now));
        for w in now.windows(2) {
            let run = w[0].xz().dist(w[1].xz());
            assert!((w[1].y - w[0].y).abs() <= 0.2 * run + 0.01, "{w:?}");
        }
        assert_eq!(points_of(&graph, &before, 1), points_of(&graph, &after, 1));
    }

    #[test]
    fn a_crossing_that_is_already_level_is_not_touched() {
        let across = [(20, -200.0, 150.0), (2, 0.0, 150.0), (21, 200.0, 150.0)];
        let (_, before, after) = levelled(
            vec![
                road(1, HighwayKind::Secondary, &MAIN),
                road(2, HighwayKind::Residential, &across),
            ],
            Ground(|_| 100.0),
        );
        // The crown of the main road is all there is between them.
        for (a, b) in before.edge_points.iter().flatten().zip(after.edge_points.iter().flatten()) {
            assert!((a.y - b.y).abs() < 0.1, "{a:?} {b:?}");
        }
    }

    #[test]
    fn a_road_that_carries_on_under_another_class_keeps_its_grade() {
        let on = [(3, 0.0, 400.0), (30, 0.0, 700.0)];
        struct Climb;
        impl TerrainSampler for Climb {
            fn sample_height(&self, _x: f64, z: f64) -> f64 {
                100.0 + 0.06 * z
            }
        }
        let graph = RoadGraph::from_roads(&[
            road(1, HighwayKind::Secondary, &MAIN),
            road(2, HighwayKind::Residential, &on),
        ])
        .expect("graph");
        let mut elevation = ElevationSolver::new(ElevationSolverConfig::default())
            .solve(&graph, &Climb)
            .expect("elevation");
        let before = elevation.edge_points.clone();
        let none = BTreeSet::new();
        level_forks(&graph, None, &none, &none, &BTreeSet::new(), &mut elevation);
        assert_eq!(before, elevation.edge_points);
    }

    #[test]
    fn two_carriageways_side_by_side_are_level_without_a_node_in_common() {
        let ground = |x: f64| 100.0 + (x - 3.0).clamp(0.0, 6.0) * 0.1;
        let beside = |x: f64| {
            let lane = [(20, x, 20.0), (21, x, 200.0), (22, x, 380.0)];
            let (graph, _, after) = levelled(
                vec![
                    road(1, HighwayKind::Secondary, &MAIN),
                    road(2, HighwayKind::Residential, &lane),
                ],
                Ground(ground),
            );
            let lane = points_of(&graph, &after, 2);
            lane.iter().map(|p| (p.y - 100.0).abs()).fold(0.0, f64::max)
        };
        assert!(beside(8.5) < 0.2, "{}", beside(8.5));
        // With a verge between them each one keeps its own height.
        assert!(beside(14.0) > 0.45, "{}", beside(14.0));
    }

    #[test]
    fn a_service_street_that_turns_beside_its_avenue_is_level_with_it() {
        // It leaves the avenue square and turns along it a couple of metres away.
        let side = [(2, 0.0, 150.0), (20, 8.5, 151.0), (21, 8.5, 200.0), (22, 9.0, 300.0)];
        let (graph, before, after) = levelled(
            vec![
                road(1, HighwayKind::Tertiary, &MAIN),
                road(2, HighwayKind::Residential, &side),
            ],
            Ground(|x| 100.0 + (x - 3.0).clamp(0.0, 5.0) * 0.2),
        );
        let off = |v: Vec<Point3>| {
            v.iter().filter(|p| p.z > 180.0).map(|p| (p.y - 100.0).abs()).fold(0.0, f64::max)
        };
        let (was, now) = (off(points_of(&graph, &before, 2)), off(points_of(&graph, &after, 2)));
        assert!(was > 0.8 && now < 0.2, "{was} -> {now}");
    }

    #[test]
    fn a_track_steeper_than_the_solver_allows_stays_on_its_hill() {
        let hill = |x: f64| 100.0 + x.clamp(0.0, 200.0) * 0.28;
        let up = [(2, 0.0, 150.0), (20, 100.0, 150.0), (21, 200.0, 150.0), (22, 320.0, 150.0)];
        let (graph, before, after) = levelled(
            vec![road(1, HighwayKind::Tertiary, &MAIN), road(2, HighwayKind::Track, &up)],
            Ground(hill),
        );
        let off = |v: Vec<Point3>| {
            v.iter()
                .filter(|p| p.x > 25.0 && p.x < 180.0)
                .map(|p| (p.y - hill(p.x)).abs())
                .fold(0.0, f64::max)
        };
        let (was, now) = (off(points_of(&graph, &before, 2)), off(points_of(&graph, &after, 2)));
        assert!(was > 3.0, "the solver keeps it on the hill: {was}");
        assert!(now < 1.2, "{now}");
        let street = points_of(&graph, &after, 2);
        for w in street.windows(2) {
            let run = w[0].xz().dist(w[1].xz());
            assert!((w[1].y - w[0].y).abs() <= 0.45 * run + 0.02, "{w:?}");
        }
    }

    #[test]
    fn a_way_that_ends_on_a_bridge_still_meets_it() {
        let mut roads = fork();
        let mut bridge = road(3, HighwayKind::Residential, &[(12, 90.0, 330.0), (13, 150.0, 330.0)]);
        bridge.bridge = true;
        bridge.layer = 1;
        roads.push(bridge);
        let (graph, before, after) = levelled(roads, Ground(bank_beside));
        assert_eq!(points_of(&graph, &before, 3), points_of(&graph, &after, 3));
        let deck = before.node_elevations[&12];
        let near = points_of(&graph, &after, 2);
        let end = near.iter().find(|p| p.x > 89.9).expect("end of the street");
        assert!((end.y - deck).abs() < 0.02, "{} {deck}", end.y);
    }

    #[test]
    fn a_difference_is_eased_off_before_the_next_one() {
        let stations: Vec<f64> = (0..=40).map(f64::from).collect();
        let mut known = vec![None; 41];
        known[10] = Some(1.0);
        known[25] = Some(-0.5);
        let out = spread(&known, &stations);
        assert_eq!((out[10], out[25]), (1.0, -0.5));
        for w in out.windows(2) {
            assert!((w[1] - w[0]).abs() < 0.2, "{w:?}");
        }
        assert!(out[40].abs() < 0.2);
    }
}
